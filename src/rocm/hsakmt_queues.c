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

#include "hsakmt_queues.h"
#include "hsakmt_memory.h"
#include "hsakmt_vm.h"
#include "hsakmt_kfd.h"
#include "mesa/util/u_math.h"
#include "util/hsakmt_util.h"

/* Values from libhsakmt src/queues.c unless noted otherwise. */

/* Debugger memory: ALIGN_UP(waves * DEBUGGER_BYTES_PER_WAVE, DEBUGGER_BYTES_ALIGN). */
#define VHSAKMT_DEBUGGER_BYTES_PER_WAVE 32
#define VHSAKMT_DEBUGGER_BYTES_ALIGN    64

/* eop_buffer_size for gfx8 and later; KFD checks it against the node's EOP size. */
#define VHSAKMT_EOP_BUFFER_SIZE 4096

/* DOORBELLS_PAGE_SIZE: 1024 doorbells of DOORBELL_SIZE (8 bytes on gfx9 and later). */
#define VHSAKMT_DOORBELLS_SIZE (1024 * UINT64_C(8))

/* KFD packs the CU mask in 32-bit words and requires a multiple of 32 bits. */
#define VHSAKMT_CU_MASK_WORD_BITS 32

struct vhsakmt_raw_queue {
   vHsaQueueResource resource;
   struct vhsakmt_kfd_bo eop;
   struct vhsakmt_kfd_bo cwsr;
   uint32_t queue_id;
   bool live;
};

/* priority_map: HSA_QUEUE_PRIORITY_MINIMUM..MAXIMUM to 0..KFD_MAX_QUEUE_PRIORITY. */
static uint32_t
vhsakmt_kernel_priority(int priority)
{
   static const uint32_t priorities[] = {0, 3, 5, 7, 9, 11, KFD_MAX_QUEUE_PRIORITY};
   return priorities[priority - HSA_QUEUE_PRIORITY_MINIMUM];
}

/* The doorbell area of a node is mapped as a whole, but never less than a page. */
static inline uint64_t
vhsakmt_doorbell_map_size(void)
{
   return MAX2((uint64_t)vhsakmt_page_size(), VHSAKMT_DOORBELLS_SIZE);
}

static inline bool
vhsakmt_is_aql_queue(HSA_QUEUE_TYPE type)
{
   return type == HSA_QUEUE_COMPUTE_AQL;
}

static inline bool
vhsakmt_valid_sdmaid(uint32_t sdmaid)
{
   return sdmaid != UINT32_MAX;
}

static bool
vhsakmt_queue_memory_contains(struct vhsakmt_context *ctx,
                              const struct vhsakmt_object *obj,
                              uint64_t address, uint64_t size)
{
   uint64_t base;

   if (!obj || !obj->bo || obj->owner_ctx != ctx || obj->guest_removed ||
       obj->registration_releasing || ctx->destroying ||
       (obj->type != VHSAKMT_OBJ_HOST_MEM && obj->type != VHSAKMT_OBJ_QUEUE_MEM))
      return false;

   HsaMemFlags flags = {.Value = obj->flags};
   if (flags.ui32.NoAddress || flags.ui32.OnlyAddress || flags.ui32.Scratch ||
       flags.ui32.ReadOnly)
      return false;

   base = vhsakmt_memory_address(obj);
   return address >= base && address - base < obj->base.size &&
          size <= obj->base.size - (address - base);
}

static bool
vhsakmt_queue_ring_valid(struct vhsakmt_context *ctx,
                         const struct vhsakmt_object *obj,
                         uint64_t address, uint64_t size)
{
   return !(address % sizeof(uint64_t)) && size <= UINT32_MAX &&
          (!size || !(size & (size - 1))) &&
          vhsakmt_queue_memory_contains(ctx, obj, address,
                                        MAX2(size, KFD_MIN_QUEUE_RING_SIZE));
}

static struct vhsakmt_object *
vhsakmt_queue_get_owned(struct vhsakmt_context *ctx, uint32_t res_id)
{
   struct vhsakmt_object *obj = vhsakmt_context_get_object_from_res_id(ctx, res_id);

   if (!obj || obj->type != VHSAKMT_OBJ_QUEUE || obj->owner_ctx != ctx ||
       obj->guest_removed || ctx->destroying || !obj->queue)
      return NULL;
   return obj;
}

static void
vhsakmt_queue_init_node_doorbell(struct vhsakmt_node *node, uint64_t doorbell_base_addr)
{
   pthread_mutex_lock(&vhsakmt_device_backend()->hsakmt_mutex);

   if (!node->doorbell_base_addr)
      node->doorbell_base_addr =
         (void *)ROUND_DOWN_TO(doorbell_base_addr, vhsakmt_page_size());

   pthread_mutex_unlock(&vhsakmt_device_backend()->hsakmt_mutex);
}

static int
vhsakmt_queue_create_doorbell_blob(struct vhsakmt_context *ctx, struct vhsakmt_node *node,
                                   uint64_t doorbell_blob_id)
{
   if (!node->doorbell_base_addr) {
      vhsa_err("invalid doorbell base address");
      return -EINVAL;
   }

   struct vhsakmt_object *obj = vhsakmt_context_object_create(
       (void *)node->doorbell_base_addr, 0,
       vhsakmt_doorbell_map_size(),
       VHSAKMT_OBJ_DOORBELL_PTR);
   if (!obj)
      return -ENOMEM;
   struct vhsakmt_usage charge = { .objects = 1 };
   if (!vhsakmt_object_charge(ctx, obj, &charge)) {
      free(obj);
      return -EDQUOT;
   }

   vhsakmt_context_object_set_blob_id(ctx, obj, doorbell_blob_id);
   return 0;
}

static int
vhsakmt_queue_create_rw_ptr_blob(struct vhsakmt_context *ctx,
                                 vHsaQueueResource *vqueue_res, uint64_t rw_ptr_blob_id)
{
   uint64_t offset;
   int fd = -1;
   int ret;
   void *mapping;

   vqueue_res->host_rw_handle =
      ROUND_DOWN_TO(vqueue_res->r.QueueWptrValue, vhsakmt_page_size());
   vqueue_res->host_write_offset =
      vqueue_res->r.QueueWptrValue - vqueue_res->host_rw_handle;
   vqueue_res->host_read_offset =
      vqueue_res->r.QueueRptrValue - vqueue_res->host_rw_handle;

   if (vqueue_res->host_write_offset > (uint64_t)vhsakmt_page_size() - sizeof(uint64_t) ||
       vqueue_res->host_read_offset > (uint64_t)vhsakmt_page_size() - sizeof(uint64_t) ||
       vqueue_res->host_write_offset % sizeof(uint64_t) ||
       vqueue_res->host_read_offset % sizeof(uint64_t))
      return -EINVAL;

   ret = HSAKMT_CALL(hsaKmtExportDMABufHandle)(HSAKMT_CTX_ARG(ctx)(void *)
                                                  vqueue_res->host_rw_handle,
                                               vhsakmt_page_size(), &fd, &offset);
   if (ret)
      return ret;
   if (fd < 0 || offset > INT64_MAX || offset % vhsakmt_page_size()) {
      if (fd >= 0)
         close(fd);
      return -EINVAL;
   }

   mapping = mmap(NULL, vhsakmt_page_size(), PROT_READ | PROT_WRITE,
                  MAP_SHARED, fd, offset);
   if (mapping == MAP_FAILED) {
      ret = -errno;
      close(fd);
      return ret;
   }

   struct vhsakmt_object *obj = vhsakmt_context_object_create(
       mapping, 0, vhsakmt_page_size(), VHSAKMT_OBJ_DOORBELL_RW_PTR);
   if (!obj) {
      munmap(mapping, vhsakmt_page_size());
      close(fd);
      return -ENOMEM;
   }
   obj->fd = fd;
   obj->owns_mapping = true;
   struct vhsakmt_usage charge = { .objects = 1, .va_bytes = vhsakmt_page_size() };
   if (!vhsakmt_object_charge(ctx, obj, &charge)) {
      munmap(mapping, vhsakmt_page_size());
      close(fd);
      free(obj);
      return -EDQUOT;
   }

   vhsakmt_context_object_set_blob_id(ctx, obj, rw_ptr_blob_id);
   return 0;
}

static int
vhsakmt_queue_mem_convert(struct vhsakmt_context *ctx, uint32_t res_id,
                          struct vhsakmt_object *queue_obj, bool is_rw_mem)
{
   struct vhsakmt_object *mem_obj = NULL;

   if (!ctx || !queue_obj) {
      vhsa_err("invalid context or queue object");
      return -EINVAL;
   }

   mem_obj = vhsakmt_context_get_object_from_res_id(ctx, res_id);
   if (!mem_obj ||
      !vhsakmt_queue_memory_contains(ctx, mem_obj, vhsakmt_memory_address(mem_obj), 0) ||
       (mem_obj->queue_obj && mem_obj->queue_obj != queue_obj)) {
      vhsa_err("cannot find queue memory bo, res_id: %d", res_id);
      return -EINVAL;
   }

   mem_obj->type = VHSAKMT_OBJ_QUEUE_MEM;
   mem_obj->queue_obj = queue_obj;

   if (is_rw_mem)
      queue_obj->queue_rw_mem = mem_obj;
   else
      queue_obj->queue_mem = mem_obj;

   return 0;
}

static int
vhsakmt_call_create_queue_api(UNUSED struct vhsakmt_context *ctx,
                              struct vhsakmt_ccmd_queue_req *req,
                              vHsaQueueResource *vqueue_res, HsaEvent *event)
{
   struct vhsakmt_raw_queue *queue = (void *)vqueue_res;
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, req->create_queue_args.NodeId);
   const HsaNodeProperties *properties = &node->node_props;
   uint64_t waves, debug_size, total_size;
   uint64_t page_size = vhsakmt_page_size();
   int ret;

   /*
    * Only the gfx10+ branch of get_num_waves() is implemented; gfx9 counts waves
    * differently. gfx12 is the newest generation validated with this backend.
    */
   if (properties->EngineId.ui32.Major < 10 || properties->EngineId.ui32.Major > 12 ||
       !properties->CwsrSize || !properties->CtlStackSize || !properties->NumXcc ||
       !properties->MaxWavesPerSIMD || properties->NumFComputeCores % properties->NumXcc)
      return HSAKMT_STATUS_NOT_SUPPORTED;
   /* get_num_waves() for gfx10+: CUs * SIMDs per CU * waves per SIMD, per XCC. */
   waves = (uint64_t)(properties->NumFComputeCores / properties->NumXcc) *
           properties->MaxWavesPerSIMD;
   if (waves > (UINT32_MAX - (VHSAKMT_DEBUGGER_BYTES_ALIGN - 1)) /
                  VHSAKMT_DEBUGGER_BYTES_PER_WAVE)
      return -EOVERFLOW;
   debug_size = align64(waves * VHSAKMT_DEBUGGER_BYTES_PER_WAVE,
                        VHSAKMT_DEBUGGER_BYTES_ALIGN);
   if (debug_size > UINT32_MAX / properties->NumXcc)
      return -EOVERFLOW;
   /* One save area plus debugger area per XCC, as hsaKmtCreateQueue() allocates. */
   total_size = ((uint64_t)properties->CwsrSize + debug_size) * properties->NumXcc;
   if (total_size > UINT64_MAX - page_size + 1)
      return -EOVERFLOW;
   total_size = (total_size + page_size - 1) & ~(page_size - 1);
   ret = vhsakmt_kfd_alloc(ctx, req->create_queue_args.NodeId,
                           align64(VHSAKMT_EOP_BUFFER_SIZE, page_size), &queue->eop);
   if (ret)
      return ret;
   ret = vhsakmt_kfd_alloc(ctx, req->create_queue_args.NodeId, total_size, &queue->cwsr);
   if (ret)
      return ret;
   /* Same header contents as hsaKmtCreateQueue() writes for each XCC. */
   for (uint32_t index = 0; index < properties->NumXcc; index++) {
      HsaUserContextSaveAreaHeader *header = (void *)((char *)queue->cwsr.cpu +
                                          (uint64_t)index * properties->CwsrSize);
      header->ErrorEventId = event ? event->EventId : 0;
      header->DebugOffset = (properties->NumXcc - index) * properties->CwsrSize;
      header->DebugSize = debug_size * properties->NumXcc;
   }
   struct kfd_ioctl_create_queue_args args = {
      .ring_base_address = req->create_queue_args.QueueAddress,
      .write_pointer_address = (uintptr_t)vqueue_res->r.Queue_write_ptr_aql,
      .read_pointer_address = (uintptr_t)vqueue_res->r.Queue_read_ptr_aql,
      .ring_size = req->create_queue_args.QueueSizeInBytes,
      .gpu_id = properties->KFDGpuID,
      .queue_type = KFD_IOC_QUEUE_TYPE_COMPUTE_AQL,
      .queue_percentage = req->create_queue_args.QueuePercentage,
      .queue_priority = vhsakmt_kernel_priority(req->create_queue_args.Priority),
      .eop_buffer_address = queue->eop.va,
      .eop_buffer_size = VHSAKMT_EOP_BUFFER_SIZE,
      .ctx_save_restore_address = queue->cwsr.va,
      .ctx_save_restore_size = properties->CwsrSize,
      .ctl_stack_size = properties->CtlStackSize,
   };
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_CREATE_QUEUE, &args);
   if (ret)
      return ret;
   queue->queue_id = args.queue_id;
   queue->live = true;
   /* KFD queue IDs start at 0; a zero QueueId marks a queue that is not live. */
   vqueue_res->r.QueueId = (uint64_t)args.queue_id + 1;
   uint64_t doorbell_size = vhsakmt_doorbell_map_size();
   uint64_t offset = args.doorbell_offset & (doorbell_size - 1);
   if (!node->doorbell_base_addr) {
      void *mapping = mmap(NULL, doorbell_size, PROT_READ | PROT_WRITE, MAP_SHARED,
                           ctx->exec_fd, args.doorbell_offset & ~(doorbell_size - 1));
      if (mapping == MAP_FAILED)
         return -errno;
      node->doorbell_base_addr = mapping;
   }
   vqueue_res->r.Queue_DoorBell_aql = (void *)((char *)node->doorbell_base_addr + offset);
   return 0;
}

static int
vhsakmt_queue_create(struct vhsakmt_context *ctx, struct vhsakmt_ccmd_queue_req *req,
                     vHsaQueueResource **p_vqueue_res)
{
   int ret = 0;
   struct vhsakmt_object *queue_obj;
   struct vhsakmt_object *ring;
   HsaEvent *event = NULL;
   vHsaQueueResource *vqueue_res;
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, req->create_queue_args.NodeId);
   if (!node || !vhsakmt_device_is_gpu_node(node)) {
      vhsa_err("invalid node %d", req->create_queue_args.NodeId);
      return HSAKMT_STATUS_INVALID_NODE_UNIT;
   }

   if (ctx->destroying || req->blob_id > UINT32_MAX ||
       !vhsakmt_context_blob_id_valid(ctx, req->blob_id) ||
       req->doorbell_blob_id > UINT32_MAX || req->rw_ptr_blob_id > UINT32_MAX ||
       (req->doorbell_blob_id &&
        (!vhsakmt_context_blob_id_valid(ctx, req->doorbell_blob_id) ||
         req->doorbell_blob_id == req->blob_id)) ||
       (req->rw_ptr_blob_id &&
        (!vhsakmt_context_blob_id_valid(ctx, req->rw_ptr_blob_id) ||
         req->rw_ptr_blob_id == req->blob_id ||
         req->rw_ptr_blob_id == req->doorbell_blob_id)) ||
       req->create_queue_args.QueuePercentage > KFD_MAX_QUEUE_PERCENTAGE ||
       req->create_queue_args.Priority < HSA_QUEUE_PRIORITY_MINIMUM ||
       req->create_queue_args.Priority > HSA_QUEUE_PRIORITY_MAXIMUM)
      return -EINVAL;

   switch (req->create_queue_args.Type) {
   case HSA_QUEUE_COMPUTE_AQL:
      break;
   case HSA_QUEUE_COMPUTE:
   case HSA_QUEUE_SDMA:
   case HSA_QUEUE_SDMA_XGMI:
   case HSA_QUEUE_SDMA_BY_ENG_ID:
      return HSAKMT_STATUS_NOT_SUPPORTED;
   default:
      return -EINVAL;
   }

   ring = vhsakmt_context_get_object_from_res_id(ctx, req->queue_mem_res_id);
   if (!vhsakmt_queue_ring_valid(ctx, ring, req->create_queue_args.QueueAddress,
                                 req->create_queue_args.QueueSizeInBytes) ||
       ring->queue_obj)
      return -EINVAL;

   if (vhsakmt_is_aql_queue(req->create_queue_args.Type)) {
      struct vhsakmt_object *rw =
         vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      uint64_t write_ptr = (uintptr_t)req->create_queue_args.Queue_write_ptr_aql;
      uint64_t read_ptr = (uintptr_t)req->create_queue_args.Queue_read_ptr_aql;

      if (req->rw_ptr_blob_id || write_ptr % sizeof(uint64_t) ||
          read_ptr % sizeof(uint64_t) || write_ptr == read_ptr ||
          !vhsakmt_queue_memory_contains(ctx, rw, write_ptr, sizeof(uint64_t)) ||
          !vhsakmt_queue_memory_contains(ctx, rw, read_ptr, sizeof(uint64_t)) ||
          rw->queue_obj)
         return -EINVAL;
   }

   if (req->create_queue_args.event_res_id) {
      struct vhsakmt_object *event_obj;

      if (req->create_queue_args.event_res_id > UINT32_MAX)
         return -EINVAL;
      event_obj = vhsakmt_context_get_object_from_res_id(
          ctx, req->create_queue_args.event_res_id);
      if (!event_obj || event_obj->type != VHSAKMT_OBJ_EVENT ||
          event_obj->owner_ctx != ctx || event_obj->guest_removed || !event_obj->bo)
         return -EINVAL;
      event = event_obj->bo;
   }

   vqueue_res = calloc(1, sizeof(struct vhsakmt_raw_queue));
   if (!vqueue_res) {
      vhsa_err("failed to alloc vHsaQueueResource");
      return -ENOMEM;
   }

   vqueue_res->queue_handle = (uint64_t)vqueue_res;
   if (vhsakmt_is_aql_queue(req->create_queue_args.Type)) {
      vqueue_res->r.Queue_write_ptr_aql = req->create_queue_args.Queue_write_ptr_aql;
      vqueue_res->r.Queue_read_ptr_aql = req->create_queue_args.Queue_read_ptr_aql;
   }

   queue_obj = vhsakmt_context_object_create((void *)vqueue_res, 0,
                                             sizeof(*vqueue_res), VHSAKMT_OBJ_QUEUE);
   if (!queue_obj) {
      ret = -ENOMEM;
      goto out_free;
   }
   queue_obj->queue = vqueue_res;
   queue_obj->owner_ctx = ctx;
   if (!vhsakmt_queue_charge(ctx, queue_obj, req->create_queue_args.NodeId,
                            req->create_queue_args.Type != HSA_QUEUE_COMPUTE &&
                            req->create_queue_args.Type != HSA_QUEUE_COMPUTE_AQL)) {
      ret = -EDQUOT;
      goto out_unbind;
   }

   if (vhsakmt_is_aql_queue(req->create_queue_args.Type)) {
      ret = vhsakmt_queue_mem_convert(ctx, req->res_id, queue_obj, true);
      if (ret)
         goto out_unbind;
   }
   ret = vhsakmt_queue_mem_convert(ctx, req->queue_mem_res_id, queue_obj, false);
   if (ret)
      goto out_unbind;

   ret = vhsakmt_call_create_queue_api(ctx, req, vqueue_res, event);
   if (ret) {
      vhsa_err("failed to create queue, ret: %d", ret);
      vhsakmt_context_object_set_blob_id(ctx, queue_obj, req->blob_id);
      goto out_free_queue_obj;
   }

   vhsakmt_context_object_set_blob_id(ctx, queue_obj, req->blob_id);

   if (vqueue_res->r.Queue_DoorBell == NULL) {
      vhsa_err("doorbell is NULL");
      ret = HSAKMT_STATUS_ERROR;
      goto out_free_queue_obj;
   }

   if (!node->doorbell_base_addr) {
      vhsakmt_queue_init_node_doorbell(node, (uint64_t)vqueue_res->r.QueueDoorBell);
      vhsa_dbg("init node %d doorbell base %p", req->create_queue_args.NodeId,
               node->doorbell_base_addr);
   }

   vqueue_res->host_doorbell = (HSAuint64)vqueue_res->r.Queue_DoorBell_aql;
   vqueue_res->host_doorbell_offset =
       vqueue_res->r.QueueDoorBell - (uint64_t)node->doorbell_base_addr;

   /* For per context doorbell first mapping */
   if (req->doorbell_blob_id) {
      ret = vhsakmt_queue_create_doorbell_blob(ctx, node, req->doorbell_blob_id);
      if (ret) {
         vhsa_err("failed to create doorbell blob, ret: %d", ret);
         goto out_free_queue_obj;
      }
   }

   /* For not AQL queue r/w ptr mapping */
   if (req->rw_ptr_blob_id && !vhsakmt_is_aql_queue(req->create_queue_args.Type)) {
      ret = vhsakmt_queue_create_rw_ptr_blob(ctx, vqueue_res, req->rw_ptr_blob_id);
      if (ret) {
         vhsa_err("failed to create rw ptr blob, ret: %d", ret);
         goto out_free_queue_obj;
      }
   }

   *p_vqueue_res = vqueue_res;
   return 0;

out_free_queue_obj:
   vhsakmt_context_free_object(&ctx->base, &queue_obj->base);
   return ret;
out_unbind:
   if (queue_obj->queue_rw_mem) {
      queue_obj->queue_rw_mem->queue_obj = NULL;
      queue_obj->queue_rw_mem->type = VHSAKMT_OBJ_HOST_MEM;
   }
   if (queue_obj->queue_mem) {
      queue_obj->queue_mem->queue_obj = NULL;
      queue_obj->queue_mem->type = VHSAKMT_OBJ_HOST_MEM;
   }
   vhsakmt_object_uncharge(queue_obj);
   free(queue_obj);
out_free:
   free(vqueue_res);
   return ret;
}

int
vhsakmt_ccmd_queue(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr)
{
   struct vhsakmt_ccmd_queue_req *req = to_vhsakmt_ccmd_queue_req(hdr);
   struct vhsakmt_context *ctx = to_vhsakmt_context(bctx);
   struct vhsakmt_ccmd_queue_rsp *rsp = NULL;
   unsigned rsp_len = sizeof(*rsp);

   if (!req || !ctx || hdr->len < sizeof(*req)) {
      vhsa_err("invalid request or context");
      return -EINVAL;
   }

   switch (req->type) {
   case VHSAKMT_CCMD_QUEUE_CREATE:
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      memset(&rsp->vqueue_res, 0, sizeof(rsp->vqueue_res));
      rsp->ret = -EOPNOTSUPP;
      break;
   case VHSAKMT_CCMD_QUEUE_CREATE_V2: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      memset(&rsp->vqueue_res, 0, sizeof(rsp->vqueue_res));
      memset(&rsp->queue_info, 0, sizeof(rsp->queue_info));
      vHsaQueueResource *vqueue_res = NULL;

      rsp->ret = vhsakmt_queue_create(ctx, req, &vqueue_res);
      if (rsp->ret == -EDQUOT)
         rsp->ret = HSAKMT_STATUS_OUT_OF_RESOURCES;
      if (!rsp->ret) {
         rsp->vqueue_res.host_doorbell_offset = vqueue_res->host_doorbell_offset;
         rsp->vqueue_res.host_write_offset = vqueue_res->host_write_offset;
         rsp->vqueue_res.host_read_offset = vqueue_res->host_read_offset;
      }

      break;
   }
   case VHSAKMT_CCMD_QUEUE_DESTROY: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));

      struct vhsakmt_object *obj =
           vhsakmt_queue_get_owned(ctx, req->res_id);
        if (!obj) {
         vhsa_err("invalid queue resource %u", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      rsp->ret = vhsakmt_object_cleanup_ready(obj);
      if (rsp->ret)
         break;
      rsp->ret = vhsakmt_destroy_native_queue(ctx, obj->queue);
      if (!rsp->ret)
         vhsakmt_context_free_object(&ctx->base, &obj->base);
      else
         vhsakmt_object_cleanup_failed(obj);
      break;
   }
   case VHSAKMT_CCMD_QUEUE_UPDATE: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));

      struct vhsakmt_object *queue_mem =
          vhsakmt_context_get_object_from_res_id(ctx, req->queue_mem_res_id);
      struct vhsakmt_object *queue = vhsakmt_queue_get_owned(ctx, req->res_id);
      if (!queue || !queue->queue->r.QueueId || queue->cleanup_failed ||
           queue->cleanup_blocked ||
          !vhsakmt_queue_ring_valid(ctx, queue_mem,
                                    req->update_queue_args.QueueAddress,
                                    req->update_queue_args.QueueSizeInBytes) ||
          queue_mem->type != VHSAKMT_OBJ_QUEUE_MEM || queue_mem->queue_obj != queue ||
          queue->queue_mem != queue_mem ||
           req->update_queue_args.QueuePercentage > KFD_MAX_QUEUE_PERCENTAGE ||
          req->update_queue_args.Priority < HSA_QUEUE_PRIORITY_MINIMUM ||
          req->update_queue_args.Priority > HSA_QUEUE_PRIORITY_MAXIMUM) {
         vhsa_err("invalid queue update for resource %u", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      struct kfd_ioctl_update_queue_args args = {
         .queue_id = ((struct vhsakmt_raw_queue *)queue->queue)->queue_id,
         .ring_base_address = req->update_queue_args.QueueAddress,
         .ring_size = req->update_queue_args.QueueSizeInBytes,
         .queue_percentage = req->update_queue_args.QueuePercentage,
         .queue_priority = vhsakmt_kernel_priority(req->update_queue_args.Priority),
      };
      rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_UPDATE_QUEUE, &args);

      break;
   }
   case VHSAKMT_CCMD_QUEUE_GET_INFO: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      memset(&rsp->queue_info, 0, sizeof(rsp->queue_info));

      struct vhsakmt_object *obj = vhsakmt_queue_get_owned(ctx, req->res_id);
      if (!obj || !obj->queue->r.QueueId) {
          vhsa_err("cannot find queue object for res_id %d", req->res_id);
          rsp->ret = -EINVAL;
          break;
      }

      rsp->ret = -EOPNOTSUPP;

      break;
   }
   case VHSAKMT_CCMD_QUEUE_SET_CU_MASK: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      struct vhsakmt_object *obj;

      if (!req->CUMaskCount || req->CUMaskCount % VHSAKMT_CU_MASK_WORD_BITS ||
          !vhsakmt_payload_fits(hdr, sizeof(*req),
                                req->CUMaskCount / VHSAKMT_CU_MASK_WORD_BITS,
                                sizeof(uint32_t),
                                VHSAKMT_CCMD_QUEUE_MAX_CU_MASK_SIZE /
                                   VHSAKMT_CU_MASK_WORD_BITS)) {
          vhsa_err("CU mask count %d exceeds max %d", req->CUMaskCount,
                   VHSAKMT_CCMD_QUEUE_MAX_CU_MASK_SIZE);
          rsp->ret = -EINVAL;
          break;
      }

         obj = vhsakmt_queue_get_owned(ctx, req->res_id);
          if (!obj || !obj->queue->r.QueueId || obj->cleanup_failed ||
             obj->cleanup_blocked) {
          vhsa_err("cannot find queue object for res_id %d", req->res_id);
          rsp->ret = -EINVAL;
          break;
      }

      struct kfd_ioctl_set_cu_mask_args args = {
         .queue_id = ((struct vhsakmt_raw_queue *)obj->queue)->queue_id,
         .num_cu_mask = req->CUMaskCount, .cu_mask_ptr = (uintptr_t)req->payload,
      };
      rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_CU_MASK, &args);

      break;
   }
   case VHSAKMT_CCMD_QUEUE_ALLOC_GWS: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      rsp->ret = -EOPNOTSUPP;
      break;
   }
   case VHSAKMT_CCMD_QUEUE_ALLOC_GWS_V2: {
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp) + sizeof(uint32_t));
      struct vhsakmt_object *obj;
      uint32_t first_gws = 0;

      if (hdr->len != sizeof(*req) ||
          req->nGWS > VHSAKMT_CCMD_QUEUE_MAX_GWS_SIZE) {
          vhsa_err("GWS count %d exceeds max %d", req->nGWS,
                   VHSAKMT_CCMD_QUEUE_MAX_GWS_SIZE);
          rsp->ret = -EINVAL;
          break;
      }

         obj = vhsakmt_queue_get_owned(ctx, req->res_id);
          if (!obj || !obj->queue->r.QueueId || obj->cleanup_failed ||
             obj->cleanup_blocked) {
          vhsa_err("cannot find queue object for res_id %d", req->res_id);
          rsp->ret = -EINVAL;
          break;
      }

      struct kfd_ioctl_alloc_queue_gws_args args = {
         .queue_id = ((struct vhsakmt_raw_queue *)obj->queue)->queue_id,
         .num_gws = req->nGWS,
      };
      rsp->ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_ALLOC_QUEUE_GWS, &args);
      first_gws = args.first_gws;
      if (!rsp->ret)
         memcpy(rsp->payload, &first_gws, sizeof(first_gws));

      break;
   }
   default:
      VHSA_RSP_ALLOC(ctx, hdr, sizeof(*rsp));
      rsp->ret = -EOPNOTSUPP;
      vhsa_err("unsupported queue command %d", req->type);
      break;
   }

   if (rsp && rsp->ret)
      vhsa_err("queue command type %d failed, ret %d", req->type, rsp->ret);

   return 0;
}

int
vhsakmt_destroy_native_queue(UNUSED struct vhsakmt_context *ctx, vHsaQueueResource *queue)
{
   struct vhsakmt_raw_queue *raw = (void *)queue;
   int ret;

   if (!queue)
      return 0;

   if (raw->live) {
      struct kfd_ioctl_destroy_queue_args args = {.queue_id = raw->queue_id};
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_DESTROY_QUEUE, &args);
      if (ret)
         return ret;
      raw->live = false;
      queue->r.QueueId = 0;
   }
   ret = vhsakmt_kfd_free(ctx, &raw->eop);
   if (ret)
      return ret;
   return vhsakmt_kfd_free(ctx, &raw->cwsr);
}

int
vhsakmt_free_queue_obj(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   int ret;

   if (!obj || !ctx)
      return -EINVAL;

   ret = vhsakmt_destroy_native_queue(ctx, obj->queue);
   if (ret)
      return ret;

   if (obj->queue_rw_mem) {
      obj->queue_rw_mem->queue_obj = NULL;
      vhsakmt_context_free_object(&ctx->base, &obj->queue_rw_mem->base);
   }

   if (obj->queue_mem && obj->queue_mem != obj->queue_rw_mem) {
      obj->queue_mem->queue_obj = NULL;
      vhsakmt_context_free_object(&ctx->base, &obj->queue_mem->base);
   }

   free(obj->queue);
   obj->queue = NULL;
   return 0;
}
