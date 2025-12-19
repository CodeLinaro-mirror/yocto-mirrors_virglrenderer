/*
 * Copyright 2025 Advanced Micro Devices, Inc.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
 * THE COPYRIGHT HOLDER(S) OR AUTHOR(S) BE LIABLE FOR ANY CLAIM, DAMAGES OR
 * OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE,
 * ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 */

#include "hsakmt_events.h"
#include "util/hsakmt_util.h"
#include "hsakmt_memory.h"
#include "hsakmt_kfd.h"

static int
vhsakmt_event_page_init(struct vhsakmt_context *ctx)
{
   uint32_t node_id;
   int ret;

   if (ctx->event_page)
      return ctx->event_page->mapped_nodes == vhsakmt_kfd_gpu_nodes(ctx) ? 0 : -EBUSY;
   for (node_id = 0; node_id < HSAKMT_NODE_COUNT(ctx); node_id++) {
      if (HSAKMT_GET_NODE(ctx, node_id)->node_props.KFDGpuID)
         break;
   }
   if (node_id == HSAKMT_NODE_COUNT(ctx))
      return -ENODEV;
   ctx->event_page = calloc(1, sizeof(*ctx->event_page));
   if (!ctx->event_page)
      return -ENOMEM;
   ret = vhsakmt_kfd_alloc(ctx, node_id, KFD_SIGNAL_EVENT_LIMIT * sizeof(uint64_t),
                           ctx->event_page);
   /* Any GPU may write an event mailbox, as with fmm's all-GPU default map. */
   if (!ret)
      ret = vhsakmt_kfd_bo_map_nodes(ctx, ctx->event_page, vhsakmt_kfd_gpu_nodes(ctx));
   return ret;
}

int
vhsakmt_release_event_pages(struct vhsakmt_context *ctx)
{
   if (!ctx->event_page)
      return 0;
   if (ctx->exec_fd >= 0)
      return -EBUSY;
   ctx->event_page->mapped_nodes = 0;
   ctx->event_page->handle = 0;
   int ret = vhsakmt_kfd_free(ctx, ctx->event_page);
   if (ret)
      return ret;
   free(ctx->event_page);
   ctx->event_page = NULL;
   return 0;
}

int
vhsakmt_free_event_obj(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   int ret;

   if (!obj || obj->type != VHSAKMT_OBJ_EVENT)
      return -EINVAL;
   if (!obj->bo)
      return 0;

   HsaEvent *event = obj->bo;
   struct kfd_ioctl_destroy_event_args args = {.event_id = event->EventId};
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_DESTROY_EVENT, &args);
   if (!ret) {
      free(event);
      obj->bo = NULL;
   }
   return ret;
}

static void
vhsakmt_trap_cleanup_failed(struct vhsakmt_context *ctx)
{
   struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};

   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *obj = entry->data;
         if (obj->trap_bound)
            vhsakmt_object_cleanup_failed(obj);
      }
   }
}

int
vhsakmt_clear_trap_handlers(struct vhsakmt_context *ctx)
{
   struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};
   int ret;

   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *obj = entry->data;
         if (obj->trap_bound) {
            ret = vhsakmt_object_cleanup_ready(obj);
            if (ret)
               return ret;
         }
      }
   }
   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);
      if (!node->trap_active)
         continue;
      struct kfd_ioctl_set_trap_handler_args args = {.gpu_id = node->node_props.KFDGpuID};
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_TRAP_HANDLER, &args);
      if (ret) {
         vhsakmt_trap_cleanup_failed(ctx);
         return ret;
      }
      node->trap_active = false;
   }
   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *obj = entry->data;
         obj->trap_bound = false;
      }
   }
   return 0;
}

int
vhsakmt_ccmd_event(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr)
{
   struct vhsakmt_ccmd_event_req *req = to_vhsakmt_ccmd_event_req(hdr);
   struct vhsakmt_context *ctx = to_vhsakmt_context(bctx);
   struct vhsakmt_ccmd_event_rsp *rsp;
   struct vhsakmt_object *obj;
   HsaEvent *event;

   switch (req->type) {
   case VHSAKMT_CCMD_EVENT_CREATE:
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      memset(&rsp->vevent, 0, sizeof(rsp->vevent));
      rsp->ret = -EOPNOTSUPP;
      break;

   case VHSAKMT_CCMD_EVENT_CREATE_V2: {
      HsaEventDescriptor descriptor = {0};

      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      memset(&rsp->vevent, 0, sizeof(rsp->vevent));
      if (hdr->len != sizeof(*req) || ctx->destroying || req->blob_id > UINT32_MAX ||
           !vhsakmt_context_blob_id_valid(ctx, req->blob_id) ||
           req->create_args.EventDesc.EventType >= HSA_EVENTTYPE_MAXID) {
         rsp->ret = -EINVAL;
         break;
      }
      obj = vhsakmt_context_object_create(NULL, 0, sizeof(*event), VHSAKMT_OBJ_EVENT);
      if (!obj) {
         rsp->ret = -ENOMEM;
         break;
      }
      struct vhsakmt_usage charge = { .objects = 1 };
      if (!vhsakmt_object_charge(ctx, obj, &charge)) {
         free(obj);
         rsp->ret = HSAKMT_STATUS_OUT_OF_RESOURCES;
         break;
      }
      event = NULL;
      descriptor.EventType = req->create_args.EventDesc.EventType;
      descriptor.NodeId = req->create_args.EventDesc.NodeId;

      rsp->ret = vhsakmt_event_page_init(ctx);
      if (!rsp->ret) {
         event = calloc(1, sizeof(*event));
         if (!event)
            rsp->ret = -ENOMEM;
      }
      struct kfd_ioctl_create_event_args args = {
         .event_page_offset = ctx->event_page && !ctx->event_page_registered ?
                              ctx->event_page->handle : 0,
         .event_type = descriptor.EventType,
         .auto_reset = !req->create_args.ManualReset,
         .node_id = descriptor.NodeId,
      };
      if (!rsp->ret)
         rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_CREATE_EVENT, &args);
      if (rsp->ret) {
         vhsa_err("create event failed, ret: %d", rsp->ret);
         free(event);
         vhsakmt_object_uncharge(obj);
         free(obj);
         break;
      }

      obj->bo = event;
      ctx->event_page_registered = true;
      vhsakmt_context_object_set_blob_id(ctx, obj, req->blob_id);
      event->EventId = args.event_id;
      event->EventData.EventType = descriptor.EventType;
      event->EventData.HWData1 = args.event_id;
      event->EventData.HWData3 = args.event_trigger_data;
      if (args.event_page_offset && args.event_slot_index < KFD_SIGNAL_EVENT_LIMIT)
         event->EventData.HWData2 =
            ctx->event_page->va + args.event_slot_index * sizeof(uint64_t);
      if (req->create_args.IsSignaled &&
          (descriptor.EventType == HSA_EVENTTYPE_SIGNAL ||
           descriptor.EventType == HSA_EVENTTYPE_DEBUG_EVENT)) {
         struct kfd_ioctl_set_event_args signaled = {.event_id = args.event_id};
         rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_EVENT, &signaled);
      }
      if (rsp->ret) {
         vhsakmt_context_free_object(&ctx->base, &obj->base);
         break;
      }
      rsp->vevent.event.EventId = event->EventId;
      rsp->vevent.event.EventData.EventType = event->EventData.EventType;
      rsp->vevent.event.EventData.HWData1 = event->EventData.HWData1;
      rsp->vevent.event.EventData.HWData2 = event->EventData.HWData2;
      rsp->vevent.event.EventData.HWData3 = event->EventData.HWData3;
      break;
   }

   case VHSAKMT_CCMD_EVENT_DESTROY:
   case VHSAKMT_CCMD_EVENT_SET:
   case VHSAKMT_CCMD_EVENT_RESET:
   case VHSAKMT_CCMD_EVENT_QUERY_STATE:
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));

      obj = vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj || obj->type != VHSAKMT_OBJ_EVENT || !obj->bo ||
          obj->owner_ctx != ctx || obj->guest_removed || ctx->destroying) {
         rsp->ret = -EINVAL;
         break;
      }

      switch (req->type) {
      case VHSAKMT_CCMD_EVENT_DESTROY:
         rsp->ret = vhsakmt_object_cleanup_ready(obj);
         if (rsp->ret)
            break;
         rsp->ret = vhsakmt_free_event_obj(ctx, obj);
         if (!rsp->ret)
            vhsakmt_context_free_object(&ctx->base, &obj->base);
         else
            vhsakmt_object_cleanup_failed(obj);
         break;
      case VHSAKMT_CCMD_EVENT_SET:
      {
         struct kfd_ioctl_set_event_args args = {.event_id =
                                                    ((HsaEvent *)obj->bo)->EventId};
         rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_EVENT, &args);
         break;
      }
      case VHSAKMT_CCMD_EVENT_RESET:
      {
         struct kfd_ioctl_reset_event_args args = {.event_id =
                                                      ((HsaEvent *)obj->bo)->EventId};
         rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_RESET_EVENT, &args);
         break;
      }
      case VHSAKMT_CCMD_EVENT_QUERY_STATE:
         rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
         break;
      }

      break;

   case VHSAKMT_CCMD_EVENT_WAIT_ON_MULTI_EVENTS:
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      rsp->ret = -ENOSYS;
      vhsa_err("multi-event wait not supported");
      break;

   case VHSAKMT_CCMD_EVENT_SET_TRAP: {
      struct vhsakmt_node *node;
      struct vhsakmt_object *code = NULL, *buffer = NULL;
      uint64_t code_address = req->set_trap_handler_args.TrapHandlerBaseAddress;
      uint64_t code_size = req->set_trap_handler_args.TrapHandlerSizeInBytes;
      uint64_t buffer_address = req->set_trap_handler_args.TrapBufferBaseAddress;
      uint64_t buffer_size = req->set_trap_handler_args.TrapBufferSizeInBytes;

      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      node = HSAKMT_GET_NODE(ctx, req->set_trap_handler_args.NodeId);
      if (hdr->len != sizeof(*req) || ctx->destroying ||
          vhsakmt_device_backend()->quarantined || !node || !node->node_props.KFDGpuID ||
          (!!code_address != !!code_size) || (!!buffer_address != !!buffer_size) ||
          (!code_address && buffer_address) || code_address % 256 || buffer_address % 8) {
         rsp->ret = HSAKMT_STATUS_INVALID_PARAMETER;
         break;
      }
      if (code_address) {
         code = vhsakmt_trap_memory_object(ctx, code_address, code_size,
                                          req->set_trap_handler_args.NodeId, false);
         if (buffer_address)
            buffer = vhsakmt_trap_memory_object(ctx, buffer_address, buffer_size,
                                               req->set_trap_handler_args.NodeId, true);
         if (!code || (buffer_address && !buffer)) {
            rsp->ret = HSAKMT_STATUS_INVALID_PARAMETER;
            break;
         }
         code->trap_bound = true;
         if (buffer)
            buffer->trap_bound = true;
         node->trap_active = true;
      } else if (!node->trap_active) {
         rsp->ret = HSAKMT_STATUS_SUCCESS;
         break;
      }
      struct kfd_ioctl_set_trap_handler_args args = {
         .gpu_id = node->node_props.KFDGpuID,
         .tba_addr = code_address,
         .tma_addr = buffer_address,
      };
      rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_TRAP_HANDLER, &args);
      if (rsp->ret)
         vhsakmt_trap_cleanup_failed(ctx);
      else if (!code_address)
         node->trap_active = false;
      break;
   }

   default:
      vhsa_err("unsupported event command %d", req->type);
      return -EINVAL;
   }

   if (rsp && rsp->ret)
      vhsa_err("event command type %d failed, ret %d", req->type, rsp->ret);

   return 0;
}
