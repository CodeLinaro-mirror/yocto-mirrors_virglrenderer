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

#include <drm/amdgpu_drm.h>
#include <time.h>
#include <xf86drm.h>

#include "hsakmt_query.h"
#include "util/hsakmt_util.h"
#include "hsakmt_context.h"
#include "hsakmt_device.h"
#include "hsakmt_vm.h"
#include "hsakmt_memory.h"
#include "hsakmt_kfd.h"

HSAKMT_STATUS
vhsakmt_runtime_enable(struct vhsakmt_context *ctx, bool setup_ttmp)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   HSAKMT_STATUS ret = HSAKMT_STATUS_SUCCESS;

   pthread_mutex_lock(&b->hsakmt_mutex);
#ifndef USE_HSAKMT_CTX_API
   if (b->runtime_error) {
      ret = b->runtime_error;
      goto out;
   }
#endif
   if (ctx->runtime_enabled) {
      if (ctx->runtime_setup_ttmp != setup_ttmp)
         ret = HSAKMT_STATUS_UNAVAILABLE;
      goto out;
   }

#ifndef USE_HSAKMT_CTX_API
   if (b->runtime_users) {
      if (b->runtime_setup_ttmp != setup_ttmp) {
         ret = HSAKMT_STATUS_UNAVAILABLE;
         goto out;
      }
   } else
#endif
   {
      struct kfd_ioctl_runtime_enable_args args = {
         .mode_mask = KFD_RUNTIME_ENABLE_MODE_ENABLE_MASK |
                (setup_ttmp ? KFD_RUNTIME_ENABLE_MODE_TTMP_SAVE_MASK : 0),
      };
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_RUNTIME_ENABLE, &args);
      if (ret)
         goto out;
   }

#ifndef USE_HSAKMT_CTX_API
   b->runtime_users++;
   b->runtime_setup_ttmp = setup_ttmp;
#endif
   ctx->runtime_enabled = true;
   ctx->runtime_setup_ttmp = setup_ttmp;
out:
   pthread_mutex_unlock(&b->hsakmt_mutex);
   if (ret)
      vhsa_err("runtime enable failed, ret %d", ret);
   return ret;
}

HSAKMT_STATUS
vhsakmt_runtime_disable(struct vhsakmt_context *ctx)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   HSAKMT_STATUS ret = HSAKMT_STATUS_SUCCESS;

   pthread_mutex_lock(&b->hsakmt_mutex);
   if (!ctx->runtime_enabled)
      goto out;

#ifndef USE_HSAKMT_CTX_API
   assert(b->runtime_users);
   if (b->runtime_users == 1)
#endif
   {
      /* The next native enable clears stale MES process-context state. */
      struct kfd_ioctl_runtime_enable_args args = {0};
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_RUNTIME_ENABLE, &args);
#ifndef USE_HSAKMT_CTX_API
      b->runtime_error = ret;
#endif
      if (ret)
         goto out;
   }

#ifndef USE_HSAKMT_CTX_API
   b->runtime_users--;
#endif
   ctx->runtime_enabled = false;
out:
   pthread_mutex_unlock(&b->hsakmt_mutex);
   if (ret)
      vhsa_err("runtime disable failed, ret %d", ret);
   return ret;
}

int
vhsakmt_ccmd_query_info(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr)
{
   const struct vhsakmt_ccmd_query_info_req *req = to_vhsakmt_ccmd_query_info_req(hdr);
   struct vhsakmt_context *ctx = to_vhsakmt_context(bctx);
   struct vhsakmt_ccmd_query_info_rsp *rsp = NULL;
   unsigned rsp_len = sizeof(*rsp);

   switch (req->type) {
   case VHSAKMT_CCMD_QUERY_GPU_INFO: {
      amdgpu_device_handle device =
          vhsakmt_context_get_drm_device(ctx, req->drm_command_args.device_id);
      struct amdgpu_gpu_info info = {0};

      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      memset(&rsp->gpu_info, 0, sizeof(rsp->gpu_info));
      if (hdr->len != sizeof(*req) || req->drm_command_args.command || !device) {
         rsp->ret = -EINVAL;
         break;
      }
      if (req->drm_command_args.version != VHSAKMT_DRM_PROTOCOL_VERSION) {
         rsp->ret = -EOPNOTSUPP;
         break;
      }
      rsp->ret = amdgpu_query_gpu_info(device, &info);
      if (!rsp->ret)
         rsp->gpu_info = info;

      break;
   }
   case VHSAKMT_CCMD_QUERY_OPEN_KFD: {
      struct vhsakmt_backend *b = vhsakmt_device_backend();
      int ret;

      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = HSAKMT_STATUS_SUCCESS;

      if (b->vamgr_vm_base_addr_type == VHSA_VAMGR_VM_TYPE_NEGOTIATED &&
          !b->vamgr_initialized) {
         ret = vhsakmt_device_vm_init_negotiated(b, req->open_kfd_args.cur_vm_start);
         if (ret) {
            vhsa_err("failed to initialize VM in negotiated mode: %d", ret);
            rsp->ret = HSAKMT_STATUS_ERROR;
            break;
         }
         vhsakmt_device_dump_va_space(b, ctx);
      }

      rsp->open_kfd_rsp.vm_start = VHSA_VAMGR.vm_va_base_addr;
      rsp->open_kfd_rsp.vm_size = VHSA_VAMGR.vm_va_high_addr -
                                  VHSA_VAMGR.vm_va_base_addr;
      rsp->open_kfd_rsp.features = VHSAKMT_WIRE_FEATURE_POINTERS_V2;

      break;
   }
   case VHSAKMT_CCMD_QUERY_TILE_CONFIG: {
      HSAuint32 num_tile_configs = req->tile_config_args.config.NumTileConfigs;
      HSAuint32 num_macro_tile_configs = req->tile_config_args.config.NumMacroTileConfigs;
      void *temp_tile_config;
      void *temp_macro_tile_config;

      if (num_tile_configs > VHSAKMT_CCMD_QUERY_MAX_TILE_CONFIG ||
          num_macro_tile_configs > VHSAKMT_CCMD_QUERY_MAX_TILE_CONFIG) {
         vhsa_err("invalid num tile configs or num macro tile configs: %d, %d",
                  num_tile_configs, num_macro_tile_configs);
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = -EINVAL;
         break;
      }

      rsp_len = size_add(num_tile_configs * sizeof(HSAuint32), rsp_len);
      rsp_len = size_add(num_macro_tile_configs * sizeof(HSAuint32), rsp_len);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);

      rsp->tile_config_rsp = req->tile_config_args.config;
      temp_tile_config = req->tile_config_args.config.TileConfig;
      temp_macro_tile_config = req->tile_config_args.config.MacroTileConfig;

      rsp->tile_config_rsp.TileConfig = (void *)rsp->payload;
      rsp->tile_config_rsp.MacroTileConfig =
         (void *)((uint8_t *)rsp->payload + num_tile_configs * sizeof(HSAuint32));

      rsp->ret = HSAKMT_CALL(hsaKmtGetTileConfig)(HSAKMT_CTX_ARG(ctx)
                                                   req->tile_config_args.NodeId,
                                                   &rsp->tile_config_rsp);

      rsp->tile_config_rsp.TileConfig = temp_tile_config;
      rsp->tile_config_rsp.MacroTileConfig = temp_macro_tile_config;
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_VER: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = hsaKmtGetVersion(&rsp->kfd_version);
      break;
   }
   case VHSAKMT_CCMD_QUERY_REL_SYS_PROP: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      /* Do nothing, release sys prop in device destroy */
      rsp->ret = 0;
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_SYS_PROP: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = HSAKMT_CALL(hsaKmtAcquireSystemProperties)(HSAKMT_CTX_ARG(ctx)
                                                             &rsp->sys_props);
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_NODE_PROP: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = HSAKMT_CALL(hsaKmtGetNodeProperties)(HSAKMT_CTX_ARG(ctx)
                                                       req->NodeID, &rsp->node_props);
      if (!rsp->ret)
         rsp->node_props.Capability.ui32.SVMAPISupported = 0;
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_XNACK_MODE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = HSAKMT_CALL(hsaKmtGetXNACKMode)(HSAKMT_CTX_ARG(ctx) &rsp->xnack_mode);
      break;
   }
   case VHSAKMT_CCMD_QUERY_RUN_TIME_ENABLE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = vhsakmt_runtime_enable(ctx, req->run_time_enable_args.setupTtmp);
      break;
   }
   case VHSAKMT_CCMD_QUERY_RUN_TIME_DISABLE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = vhsakmt_runtime_disable(ctx);
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_NOD_MEM_PROP: {
      HSAuint32 node_id = req->node_mem_prop_args.NodeId;
      HSAuint32 num_banks = req->node_mem_prop_args.NumBanks;
      HsaMemoryProperties *mem_prop;

      if (num_banks > VHSAKMT_CCMD_QUERY_MAX_GET_NOD_MEM_PROP) {
         vhsa_err("invalid get node mem property num banks: %d", num_banks);
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = -EINVAL;
         break;
      }

      rsp_len = size_add(num_banks * sizeof(HsaMemoryProperties), rsp_len);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);

      mem_prop = calloc(num_banks, sizeof(*mem_prop));
      if (!mem_prop) {
         rsp->ret = -ENOMEM;
         break;
      }

      rsp->ret = HSAKMT_CALL(hsaKmtGetNodeMemoryProperties)(HSAKMT_CTX_ARG(ctx) node_id,
                                                            num_banks, mem_prop);
      if (!rsp->ret)
         memcpy(rsp->payload, mem_prop, num_banks * sizeof(*mem_prop));
      free(mem_prop);
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_NOD_CACHE_PROP: {
      HSAuint32 num_caches = req->node_cache_prop_args.NumCaches;
      HsaCacheProperties *cache_prop;

      if (num_caches > VHSAKMT_CCMD_QUERY_MAX_GET_NOD_CACHE_PROP) {
         vhsa_err("invalid get node cache property num caches: %d", num_caches);
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = -EINVAL;
         break;
      }

      rsp_len = size_add(num_caches * sizeof(HsaCacheProperties), rsp_len);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);

      cache_prop = calloc(num_caches, sizeof(*cache_prop));
      if (!cache_prop) {
         rsp->ret = -ENOMEM;
         break;
      }

      rsp->ret = HSAKMT_CALL(hsaKmtGetNodeCacheProperties)(
         HSAKMT_CTX_ARG(ctx) req->node_cache_prop_args.NodeId,
         req->node_cache_prop_args.ProcessorId, num_caches, cache_prop);
      if (!rsp->ret)
         memcpy(rsp->payload, cache_prop, num_caches * sizeof(*cache_prop));
      free(cache_prop);
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_NOD_IO_LINK_PROP: {
      HSAuint32 node_id = req->node_io_link_args.NodeId;
      HSAuint32 num_io_links = req->node_io_link_args.NumIoLinks;
      HsaIoLinkProperties *io_link_prop;

      if (num_io_links > VHSAKMT_CCMD_QUERY_MAX_GET_NOD_IO_LINK_PROP) {
         vhsa_err("invalid node io link count: %d", num_io_links);
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = -EINVAL;
         break;
      }

      rsp_len = size_add(num_io_links * sizeof(HsaIoLinkProperties), rsp_len);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);

      io_link_prop = calloc(num_io_links, sizeof(*io_link_prop));
      if (!io_link_prop) {
         rsp->ret = -ENOMEM;
         break;
      }

      rsp->ret = HSAKMT_CALL(hsaKmtGetNodeIoLinkProperties)(HSAKMT_CTX_ARG(ctx) node_id,
                                                            num_io_links, io_link_prop);
      if (!rsp->ret)
         memcpy(rsp->payload, io_link_prop, num_io_links * sizeof(*io_link_prop));
      free(io_link_prop);
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_CLOCK_COUNTERS: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = HSAKMT_CALL(hsaKmtGetClockCounters)(HSAKMT_CTX_ARG(ctx) req->NodeID,
                                                     &rsp->clock_counters);
      break;
   }
   case VHSAKMT_CCMD_QUERY_POINTER_INFO:
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      memset(&rsp->ptr_info, 0, sizeof(rsp->ptr_info));
      rsp->ret = -EOPNOTSUPP;
      break;
   case VHSAKMT_CCMD_QUERY_POINTER_INFO_V2: {
      HsaPointerInfo info = {0};
      HSAuint32 mapped_nodes[VHSAKMT_KFD_MAX_NODES];
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->pointer_info_args.res_id);
      uint64_t address = req->pointer_info_args.address;
      uint64_t base = obj ? vhsakmt_memory_address(obj) : 0;
        uint64_t size = obj ? obj->base.size : 0;
      int ret = -EINVAL;

        if (obj && obj->type == VHSAKMT_OBJ_DMA_BUF) {
          base = obj->userptr_registered ? (uintptr_t)obj->registered_address : 0;
          size = obj->registered_size;
        }

      if (hdr->len == sizeof(*req) && !req->pointer_info_args.reserved &&
          !ctx->destroying && obj && obj->owner_ctx == ctx &&
          !obj->guest_removed && !obj->registration_releasing && base &&
          (obj->type == VHSAKMT_OBJ_HOST_MEM || obj->type == VHSAKMT_OBJ_QUEUE_MEM ||
           obj->type == VHSAKMT_OBJ_USERPTR || obj->type == VHSAKMT_OBJ_DMA_BUF ||
           obj->type == VHSAKMT_OBJ_SCRATCH_MAP_MEM) &&
          address >= base && address - base < size) {
         if (obj->exec_owned) {
            /* The native allocator does not own this BO; mirror fmm's answer. */
            info.Type = HSA_POINTER_ALLOCATED;
            info.Node = obj->info_node;
            info.MemFlags.Value = obj->flags;
            info.SizeInBytes = obj->base.size;
            info.NRegisteredNodes = obj->userptr_registered ? 1 : 0;
            info.RegisteredNodes = &obj->exec_bo.node_id;
            for (uint32_t index = 0; index < VHSAKMT_KFD_MAX_NODES; index++) {
               if (obj->exec_bo.mapped_nodes & vhsakmt_node_bit(index))
                  mapped_nodes[info.NMappedNodes++] = index;
            }
            info.MappedNodes = mapped_nodes;
            ret = 0;
         } else if (obj->reservation_only) {
            ret = -EINVAL;
         } else {
            ret = HSAKMT_CALL(hsaKmtQueryPointerInfo)(
               HSAKMT_CTX_ARG(ctx)(char *) obj->bo + (address - base), &info);
         }
      }
      if (!ret && (info.NRegisteredNodes > VHSAKMT_MEMORY_MAX_NODES ||
                   info.NMappedNodes > VHSAKMT_MEMORY_MAX_NODES))
         ret = -EOVERFLOW;
      if (!ret && ((info.NRegisteredNodes && !info.RegisteredNodes) ||
                   (info.NMappedNodes && !info.MappedNodes)))
         ret = -EIO;

      if (!ret)
         rsp_len += (info.NRegisteredNodes + info.NMappedNodes) * sizeof(HSAuint32);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      memset(&rsp->ptr_info, 0, sizeof(rsp->ptr_info));
      rsp->ret = ret;
      if (ret)
         break;

      rsp->ptr_info.Type = info.Type;
      rsp->ptr_info.Node = info.Node;
      rsp->ptr_info.MemFlags = info.MemFlags;
      rsp->ptr_info.GPUAddress = obj->va ? obj->va : info.GPUAddress;
      rsp->ptr_info.SizeInBytes = info.SizeInBytes;
      rsp->ptr_info.NRegisteredNodes = info.NRegisteredNodes;
      rsp->ptr_info.NMappedNodes = info.NMappedNodes;
      if (info.NRegisteredNodes)
         memcpy(rsp->payload, info.RegisteredNodes,
                info.NRegisteredNodes * sizeof(HSAuint32));
      if (info.NMappedNodes)
         memcpy(rsp->payload + info.NRegisteredNodes * sizeof(HSAuint32),
                info.MappedNodes, info.NMappedNodes * sizeof(HSAuint32));

      break;
   }
   case VHSAKMT_CCMD_QUERY_NANO_TIME: {
      struct timespec tp;

      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);

      clock_gettime(CLOCK_MONOTONIC, &tp);
      rsp->nano_time_rsp.nano_time =
          (uint64_t)tp.tv_sec * (1000ULL * 1000ULL * 1000ULL) + (uint64_t)tp.tv_nsec;
      rsp->ret = 0;
      break;
   }
   case VHSAKMT_CCMD_QUERY_GET_RUNTIME_CAPS: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret =
         HSAKMT_CALL(hsaKmtGetRuntimeCapabilities)(HSAKMT_CTX_ARG(ctx) & rsp->caps);
      break;
   }
   case VHSAKMT_CCMD_QUERY_AMDGPU_DEVICE_HANDLE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
        memset(&rsp->device_handle_rsp, 0, sizeof(rsp->device_handle_rsp));
        rsp->ret = -EOPNOTSUPP;
      break;
   }
   case VHSAKMT_CCMD_QUERY_DRM_CMD_WRITE_READ: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = -EOPNOTSUPP;
      break;
   }
   case VHSAKMT_CCMD_QUERY_DRM_DEVICE: {
      uint32_t node_id = req->drm_device_args.NodeId;
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, node_id);
      amdgpu_device_handle device = NULL;

      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      memset(&rsp->drm_device_rsp, 0, sizeof(rsp->drm_device_rsp));
      if (ctx->destroying || hdr->len != sizeof(*req) || req->drm_device_args.reserved) {
         rsp->ret = -EINVAL;
         break;
      }
      if (req->drm_device_args.version != VHSAKMT_DRM_PROTOCOL_VERSION) {
         rsp->ret = -EOPNOTSUPP;
         break;
      }
      if (!node || !vhsakmt_device_is_gpu_node(node)) {
         rsp->ret = -EINVAL;
         break;
      }
      if (!ctx->drm_devices) {
         ctx->drm_devices = calloc(HSAKMT_NODE_COUNT(ctx),
                                   sizeof(*ctx->drm_devices));
         if (!ctx->drm_devices) {
            rsp->ret = -ENOMEM;
            break;
         }
         ctx->drm_device_count = HSAKMT_NODE_COUNT(ctx);
      }
      if (node_id >= ctx->drm_device_count) {
         rsp->ret = -EINVAL;
         break;
      }
      if (!ctx->drm_devices[node_id]) {
         device = node->exec_device;
         if (!device) {
            rsp->ret = -ENODEV;
            break;
         }
         ctx->drm_devices[node_id] = device;
      }
      rsp->drm_device_rsp.device_id = (uint64_t)node_id + 1;
      rsp->drm_device_rsp.version = VHSAKMT_DRM_PROTOCOL_VERSION;
      rsp->drm_device_rsp.commands = VHSAKMT_DRM_COMMAND_INFO;
      rsp->ret = 0;
      break;
   }
   case VHSAKMT_CCMD_QUERY_DRM_COMMAND: {
        amdgpu_device_handle device =
           vhsakmt_context_get_drm_device(ctx, req->drm_command_args.device_id);
      struct drm_amdgpu_info info = req->info;
      int ret = 0;

      if (hdr->len != sizeof(*req) || info.return_pointer ||
          !info.return_size || info.return_size > VHSAKMT_DRM_INFO_MAX_SIZE) {
         ret = -EINVAL;
      } else if (req->drm_command_args.version != VHSAKMT_DRM_PROTOCOL_VERSION ||
                 req->drm_command_args.command != DRM_AMDGPU_INFO) {
         ret = -EOPNOTSUPP;
      } else if (!device) {
         ret = -EINVAL;
      }

      if (!ret) {
         switch (info.query) {
         case AMDGPU_INFO_ACCEL_WORKING:
         case AMDGPU_INFO_HW_IP_INFO:
         case AMDGPU_INFO_HW_IP_COUNT:
         case AMDGPU_INFO_TIMESTAMP:
         case AMDGPU_INFO_FW_VERSION:
         case AMDGPU_INFO_NUM_BYTES_MOVED:
         case AMDGPU_INFO_VRAM_USAGE:
         case AMDGPU_INFO_GTT_USAGE:
         case AMDGPU_INFO_VIS_VRAM_USAGE:
         case AMDGPU_INFO_VRAM_GTT:
         case AMDGPU_INFO_DEV_INFO:
         case AMDGPU_INFO_MEMORY:
            break;
         default:
            ret = -EOPNOTSUPP;
            break;
         }
      }

      if (ret) {
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = ret;
         break;
      }

      rsp_len = size_add(rsp_len, info.return_size);
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      info.return_pointer = (uintptr_t)rsp->payload;
      rsp->ret = drmCommandWrite(
           amdgpu_device_get_fd(device),
          DRM_AMDGPU_INFO, &info, sizeof(info));
      break;
   }
   case VHSAKMT_CCMD_QUERY_SET_XNACK_MODE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret =
         req->xnack_mode > 0
            ? HSAKMT_STATUS_NOT_SUPPORTED
            : HSAKMT_CALL(hsaKmtSetXNACKMode)(HSAKMT_CTX_ARG(ctx) req->xnack_mode);
      break;
   }
   case VHSAKMT_CCMD_QUERY_SPM_ACQUIRE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
#ifdef USE_HSAKMT_CTX_API
      rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
#else
      rsp->ret = hsaKmtSPMAcquire(req->NodeID);
#endif
      break;
   }
   case VHSAKMT_CCMD_QUERY_SPM_RELEASE: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
#ifdef USE_HSAKMT_CTX_API
      rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
#else
      rsp->ret = hsaKmtSPMRelease(req->NodeID);
#endif
      break;
   }
   case VHSAKMT_CCMD_QUERY_SPM_SET_DST_BUFFER: {
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
#ifdef USE_HSAKMT_CTX_API
      rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
      break;
#else
      struct vhsakmt_object *obj = NULL;
      void *dest_buffer = NULL;
      uint32_t timeout = req->spm_set_dst_buffer_args.timeout;

      if (req->spm_set_dst_buffer_args.res_id) {
         obj = vhsakmt_context_get_object_from_res_id(
            ctx, req->spm_set_dst_buffer_args.res_id);
         if (!obj) {
            if (req->spm_set_dst_buffer_args.SizeInBytes > (ctx->base.rsp_mem_sz >> 2)) {
               rsp->ret = -EINVAL;
               break;
            }
         }
      }

      if (!obj) {
         if (req->spm_set_dst_buffer_args.SizeInBytes > (ctx->base.rsp_mem_sz >> 2)) {
            rsp->ret = -EINVAL;
            break;
         }
         dest_buffer = malloc(req->spm_set_dst_buffer_args.SizeInBytes);
         if (!dest_buffer) {
            rsp->ret = -ENOMEM;
            break;
         }
      } else {
         dest_buffer = obj->bo;
      }

      rsp->ret =
         hsaKmtSPMSetDestBuffer(req->spm_set_dst_buffer_args.PreferredNode,
                                req->spm_set_dst_buffer_args.SizeInBytes, &timeout,
                                &rsp->spm_set_dst_buffer_rsp.SizeCopied, dest_buffer,
                                (bool *)&rsp->spm_set_dst_buffer_rsp.IsTileDataLoss);

      if (!obj && dest_buffer) {
         memcpy(&rsp->spm_set_dst_buffer_rsp, &rsp->payload,
                sizeof(query_spm_set_dst_buffer_rsp));
         free(dest_buffer);
      }

      rsp->spm_set_dst_buffer_rsp.timeout = timeout;

      break;
#endif
      }
   default:
      vhsa_err("unsupported query command %d", req->type);
      break;
   }

   if (rsp && rsp->ret)
      vhsa_err("query type %d failed, ret %d", req->type, rsp->ret);

   return 0;
}
