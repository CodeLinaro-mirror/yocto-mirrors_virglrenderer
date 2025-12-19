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

#include <sys/mman.h>
#include <drm/amdgpu_drm.h>

#include "hsakmt_memory.h"
#include "util/hsakmt_util.h"
#include "hsakmt_context.h"
#include "hsakmt_vm.h"
#include "vhsakmt_worker.h"
#include "hsakmt_kfd.h"
#include <hsakmt/hsakmttypes.h>

inline bool
vhsakmt_check_va_valid(UNUSED struct vhsakmt_context *ctx, UNUSED uint64_t value)
{
#ifdef VHSA_CHECK_VA_ENABLE
   if (!VHSA_VAMGR.vm_va_base_addr || !VHSA_VAMGR.vm_va_high_addr)
      return false;

   if (value >= VHSA_VAMGR.vm_va_base_addr &&
       value < VHSA_VAMGR.vm_va_high_addr)
      return true;

   return false;
#else
   return true;
#endif
}

uint64_t
vhsakmt_memory_address(const struct vhsakmt_object *obj)
{
   return obj->va ? obj->va : (uintptr_t)obj->bo;
}

static uint32_t
vhsakmt_exec_alloc_flags(HsaMemFlags flags, bool vram)
{
   uint32_t ioc = vram ? KFD_IOC_ALLOC_MEM_FLAGS_VRAM : KFD_IOC_ALLOC_MEM_FLAGS_GTT;

   /* Mirrors the native allocator's VRAM and GTT translation. */
   if (vram && flags.ui32.HostAccess)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_PUBLIC;
   if (!flags.ui32.ReadOnly)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_WRITABLE;
   if (flags.ui32.ExecuteAccess)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_EXECUTABLE;
   if (!flags.ui32.CoarseGrain)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_COHERENT;
   if (flags.ui32.Uncached)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_UNCACHED;
   if (flags.ui32.ExtendedCoherent)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_EXT_COHERENT;
   if (vram && flags.ui32.Contiguous)
      ioc |= KFD_IOC_ALLOC_MEM_FLAGS_CONTIGUOUS;
   return ioc;
}

static int
vhsakmt_exec_gpu_node(struct vhsakmt_context *ctx, uint32_t preferred)
{
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, preferred);

   if (node && vhsakmt_device_is_gpu_node(node))
      return preferred;
   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      if (vhsakmt_device_is_gpu_node(HSAKMT_GET_NODE(ctx, index)))
         return index;
   }
   return -ENODEV;
}

static int
vhsakmt_exec_alloc(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                   uint32_t preferred, HsaMemFlags flags, bool vram)
{
   int node_id = vhsakmt_exec_gpu_node(ctx, preferred);
   int ret;

   if (node_id < 0)
      return node_id;
   obj->exec_owned = true;
   obj->info_node = preferred;
   /* A NoAddress object's va is only a guest-visible handle. */
   ret = vhsakmt_kfd_bo_create(ctx, node_id, flags.ui32.NoAddress ? 0 : obj->va,
                               obj->base.size,
                               vhsakmt_exec_alloc_flags(flags, vram),
                               flags.ui32.HostAccess || !vram, &obj->exec_bo);
   if (ret && !obj->exec_bo.handle)
      obj->exec_owned = false;
   return ret;
}

static int
vhsakmt_exec_map_nodes(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                       const void *nodes, uint64_t count)
{
   HsaMemFlags flags = {.Value = obj->flags};
   uint64_t gpus = vhsakmt_kfd_gpu_nodes(ctx), mask = 0;

   if (!obj->exec_owned)
      return obj->reservation_only ? -EINVAL : -EOPNOTSUPP;
   if (!count || flags.ui32.NoAddress)
      return -EINVAL;
   for (uint64_t index = 0; index < count; index++) {
      uint32_t node_id;

      memcpy(&node_id, (const char *)nodes + index * sizeof(node_id), sizeof(node_id));
      if (!(gpus & vhsakmt_node_bit(node_id))) {
         vhsa_err("map to GPU nodes: node %u is not a GPU node (GPU mask 0x%" PRIx64 ")",
                  node_id, gpus);
         return -EINVAL;
      }
      mask |= vhsakmt_node_bit(node_id);
   }
   /* The trap handler relies on its memory staying mapped. */
   if (obj->trap_bound && (obj->exec_bo.mapped_nodes & ~mask))
      return -EBUSY;
   int ret = vhsakmt_kfd_bo_map_nodes(ctx, &obj->exec_bo, mask);
   if (!ret && obj->userptr_registered)
      obj->userptr_unmapped = false;
   return ret;
}

/* Like fmm: system memory maps to every GPU, VRAM to its owner. */
static int
vhsakmt_exec_map_default(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   HsaMemFlags flags = {.Value = obj->flags};
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, obj->info_node);
   bool vram = node && vhsakmt_device_is_gpu_node(node) && flags.ui32.NonPaged &&
               !flags.ui32.GTTAccess;
   uint64_t mask;

   if (!obj->exec_owned)
      return obj->reservation_only ? -EINVAL : -EOPNOTSUPP;
   if (flags.ui32.NoAddress)
      return -EINVAL;
   mask = vram ? vhsakmt_node_bit(obj->exec_bo.node_id) : vhsakmt_kfd_gpu_nodes(ctx);
   int ret = vhsakmt_kfd_bo_map_nodes(ctx, &obj->exec_bo, obj->exec_bo.mapped_nodes | mask);
   if (!ret && obj->userptr_registered)
      obj->userptr_unmapped = false;
   return ret;
}

/*
 * Objects without a guest VA (guest userptr registrations) keep the legacy
 * native-only mapping. It involves no KFD export/import and no exec alias.
 */
static bool
vhsakmt_native_only_mapping(const struct vhsakmt_object *obj)
{
   return !obj->exec_owned && !obj->reservation_only && !obj->va && obj->bo;
}

static int
vhsakmt_release_backing(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   if (obj->exec_owned) {
      int ret = vhsakmt_kfd_sync_pending(ctx);

      return ret ? ret : vhsakmt_kfd_bo_destroy(ctx, &obj->exec_bo);
   }
   if (obj->reservation_only) {
      if (obj->bo && (uintptr_t)obj->bo != obj->va && munmap(obj->bo, obj->base.size))
         return -errno;
      return 0;
   }
   return HSAKMT_CALL(hsaKmtFreeMemory)(HSAKMT_CTX_ARG(ctx) obj->bo, obj->base.size);
}

int
vhsakmt_gpu_unmap(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   if (obj->exec_owned)
      return vhsakmt_kfd_bo_unmap(ctx, &obj->exec_bo);
   if (obj->reservation_only)
      return 0;
   return HSAKMT_CALL(hsaKmtUnmapMemoryToGPU)(HSAKMT_CTX_ARG(ctx) obj->bo);
}

struct vhsakmt_va_op_mapping {
   struct list_head link;
   uint64_t addr;
   uint64_t size;
};

static int
vhsakmt_va_op_unmap_all(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   bool unmapped = false;

   list_for_each_entry_safe(struct vhsakmt_va_op_mapping, m, &obj->va_op_mappings, link) {
      int ret =
         amdgpu_bo_va_op(obj->import_handle, 0, m->size, m->addr, 0, AMDGPU_VA_OP_UNMAP);

      if (ret) {
         vhsa_err(
            "failed to auto-unmap orphaned VA 0x%lx size 0x%lx before bo free, ret %d",
            m->addr, m->size, ret);
         return ret;
      }
      struct vhsakmt_usage charge = { .mappings = 1, .va_bytes = m->size };
      vhsakmt_quota_release(ctx, &charge);
      list_del(&m->link);
      free(m);
      unmapped = true;
   }
   /* A failed barrier stays pending and blocks the release until it succeeds. */
   return unmapped ? vhsakmt_kfd_sync_vm(ctx, obj->import_device_id - 1) : 0;
}

static int
vhsakmt_release_import(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   int ret;

   if (obj->import_handle) {
      ret = vhsakmt_va_op_unmap_all(ctx, obj);
      if (!ret)
         ret = vhsakmt_kfd_sync_pending(ctx);
      if (ret)
         return ret;
      ret = amdgpu_bo_free(obj->import_handle);
      if (ret)
         return ret;
      obj->import_handle = NULL;
   }
   if (obj->exec_import_handle) {
      struct kfd_ioctl_free_memory_of_gpu_args args = {.handle = obj->exec_import_handle};
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_FREE_MEMORY_OF_GPU, &args);
      if (ret)
         return ret;
      obj->exec_import_handle = 0;
   }
   obj->imported = false;
   obj->import_size = 0;
   obj->import_device_id = 0;
   obj->import_refs = 0;
   return 0;
}

static int
vhsakmt_release_registration(UNUSED struct vhsakmt_context *ctx,
                             struct vhsakmt_object *obj)
{
   HsaPointerInfo info = {0};
   int ret;

   if (!obj->userptr_registered)
      return 0;
   if (!obj->registered_address)
      return -EINVAL;

   /* Registration of exec-owned memory is bookkeeping only. */
   if (obj->exec_owned) {
      obj->userptr_registered = false;
      obj->registration_releasing = false;
      obj->userptr_unmapped = false;
      obj->userptr_deregistered = false;
      obj->registered_address = NULL;
      obj->registered_size = 0;
      return 0;
   }

   obj->registration_releasing = true;
   if (!obj->userptr_unmapped) {
      ret =
         HSAKMT_CALL(hsaKmtUnmapMemoryToGPU)(HSAKMT_CTX_ARG(ctx) obj->registered_address);
      if (ret)
         return ret;
      obj->userptr_unmapped = true;
   }
   if (!obj->userptr_deregistered) {
      ret =
         HSAKMT_CALL(hsaKmtDeregisterMemory)(HSAKMT_CTX_ARG(ctx) obj->registered_address);
      if (ret)
         return ret;
      obj->userptr_deregistered = true;
   }
   ret = HSAKMT_CALL(hsaKmtQueryPointerInfo)(HSAKMT_CTX_ARG(ctx) obj->registered_address,
                                             &info);
   if (obj->type == VHSAKMT_OBJ_HOST_MEM || obj->type == VHSAKMT_OBJ_QUEUE_MEM) {
      if (ret || info.Type != HSA_POINTER_ALLOCATED || info.NRegisteredNodes ||
          info.NMappedNodes)
         return -EBUSY;
   } else if (ret != HSAKMT_STATUS_ERROR || info.Type != HSA_POINTER_UNKNOWN) {
      return -EBUSY;
   }

   obj->userptr_registered = false;
   obj->registration_releasing = false;
   obj->userptr_unmapped = false;
   obj->userptr_deregistered = false;
   obj->registered_address = NULL;
   obj->registered_size = 0;
   return 0;
}

int
vhsakmt_free_userptr(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   if (!obj || obj->type != VHSAKMT_OBJ_USERPTR)
      return -EINVAL;

   int ret = vhsakmt_release_registration(ctx, obj);
   if (ret)
      return ret;

   if (obj->userptr_alias) {
      if (!obj->bo)
         return 0;
      if (munmap(obj->bo, obj->base.size)) {
         ret = -errno;
         fprintf(stderr, "rocm: cannot unmap guest alias %p: %s\n",
                 obj->bo, strerror(errno));
         return ret;
      }
      obj->bo = NULL;
      return 0;
   }

   if (obj->iov && obj->iov_count && obj->bo) {
#ifdef VHSA_REGISTER_RANGES
      HSAKMT_CALL(hsaKmtUnmapMemoryToGPU)(HSAKMT_CTX_ARG(ctx) obj->bo);
      HSAKMT_CALL(hsaKmtDeregisterMemory)(HSAKMT_CTX_ARG(ctx) obj->bo);
#else
      munmap(obj->bo, obj->base.size);
#endif
   }

   return 0;
}

static bool
vhsakmt_range_in_scratch(uint64_t address, uint64_t size,
                         const struct vhsakmt_object *scratch)
{
   uint64_t scratch_addr = vhsakmt_memory_address(scratch);
   uint64_t offset;

   if (address < scratch_addr)
      return false;

   offset = address - scratch_addr;
   return offset <= scratch->base.size &&
          size <= scratch->base.size - offset;
}

static void
vhsakmt_register_scratch_allocation(struct vhsakmt_context *ctx,
                                    struct vhsakmt_object *scratch)
{
   assert(list_is_empty(&scratch->scratch_alloc_link));
   list_addtail(&scratch->scratch_alloc_link, &ctx->scratch_allocations);
}

static void
vhsakmt_unregister_scratch_allocation(struct vhsakmt_object *scratch)
{
   if (!list_is_empty(&scratch->scratch_alloc_link))
      list_delinit(&scratch->scratch_alloc_link);
}

static struct vhsakmt_object *
vhsakmt_find_scratch_allocation(struct vhsakmt_context *ctx,
                                uint64_t address, uint64_t size)
{
   list_for_each_entry(struct vhsakmt_object, scratch,
                       &ctx->scratch_allocations, scratch_alloc_link) {
      if (vhsakmt_range_in_scratch(address, size, scratch))
         return scratch;
   }

   return NULL;
}

static int
vhsakmt_link_scratch_map(struct vhsakmt_context *ctx,
                         struct vhsakmt_object *map)
{
   struct vhsakmt_object *scratch;

   scratch = vhsakmt_find_scratch_allocation(
       ctx, vhsakmt_memory_address(map), map->base.size);
   if (!scratch)
      return -ENOENT;

   assert(list_is_empty(&map->scratch_map_link));
   map->scratch_owner = scratch;
   list_addtail(&map->scratch_map_link, &scratch->scratch_maps);
   return 0;
}

static void
vhsakmt_unlink_scratch_map(struct vhsakmt_object *map)
{
   if (!list_is_empty(&map->scratch_map_link))
      list_delinit(&map->scratch_map_link);
   map->scratch_owner = NULL;
}

int
vhsakmt_free_scratch_map_mem(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   int ret;

   if (!obj || obj->type != VHSAKMT_OBJ_SCRATCH_MAP_MEM)
      return -EINVAL;

   if (obj->resource_refs)
      return -EAGAIN;

   if (obj->gpu_mapped) {
      vhsa_dbg("free scratch memory %p, size 0x%lx", obj->bo,
               obj->base.size);

      ret = vhsakmt_gpu_unmap(ctx, obj);
      if (ret) {
         vhsa_err("failed to unmap scratch memory %p, size 0x%lx, ret %d",
                  obj->bo, obj->base.size, ret);
         return -EBUSY;
      }
      obj->gpu_mapped = false;
   }

   if (obj->native_allocated && !obj->native_memory_freed) {
      ret = vhsakmt_release_backing(ctx, obj);
      if (ret)
         return ret;
      obj->native_memory_freed = true;
   }

   vhsakmt_unlink_scratch_map(obj);
   return 0;
}

static int
vhsakmt_unmap_scratch_maps(struct vhsakmt_context *ctx,
                           struct vhsakmt_object *scratch)
{
   int first_error = 0;

   list_for_each_entry(struct vhsakmt_object, map,
                       &scratch->scratch_maps, scratch_map_link) {
      if (map->resource_refs)
         return -EAGAIN;
   }

   list_for_each_entry_safe(struct vhsakmt_object, map,
                            &scratch->scratch_maps, scratch_map_link) {
      int ret = vhsakmt_free_scratch_map_mem(ctx, map);

      if (ret && !first_error)
         first_error = ret;
   }

   return first_error;
}

static void
vhsakmt_mark_scratch_maps_unmapped(struct vhsakmt_context *ctx,
                                   uint64_t address)
{
   list_for_each_entry(struct vhsakmt_object, scratch,
                       &ctx->scratch_allocations, scratch_alloc_link) {
      list_for_each_entry(struct vhsakmt_object, map,
                          &scratch->scratch_maps, scratch_map_link) {
         if (vhsakmt_memory_address(map) == address)
            map->gpu_mapped = false;
      }
   }
}

int
vhsakmt_free_scratch_reserve_mem(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   for (uint32_t i = 0; i < HSAKMT_NODE_COUNT(ctx); i++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, i);
      int ret;

      if (obj->bo != node->scratch_base)
         continue;

      vhsa_dbg("free scratch reserve memory node %d, addr %p, size 0x%lx",
               i, obj->bo, obj->base.size);
      if (!obj->native_memory_freed) {
         ret = vhsakmt_release_backing(ctx, obj);
         if (ret) {
            vhsa_err("failed to free native scratch reserve %p, ret %d", obj->bo, ret);
            return ret;
         }
         obj->native_memory_freed = true;
      }
      ret = hsakmt_free_from_vamgr(&VHSA_VAMGR, vhsakmt_memory_address(obj));
      if (!ret)
         node->scratch_base = NULL;
      return ret;
   }

   vhsa_err("failed to find matching node for scratch memory %p", obj->bo);
   return -EINVAL;
}

static inline bool
vhsakmt_is_scratch_obj(struct vhsakmt_object *obj)
{
   if (!obj)
      return false;

   return ((HsaMemFlags *)&obj->flags)->ui32.Scratch;
}

static inline bool
vhsakmt_is_no_address_obj(struct vhsakmt_object *obj)
{
   if (!obj)
      return false;

   return ((HsaMemFlags *)&obj->flags)->ui32.NoAddress;
}

static bool
vhsakmt_queue_mem_obj_can_remove(struct vhsakmt_object *obj)
{
   if (obj->type != VHSAKMT_OBJ_QUEUE_MEM)
      return false;

   return (obj->queue_obj == NULL) && obj->guest_removed;
}

int
vhsakmt_free_host_mem(struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   int ret;

   if (!obj || (obj->type != VHSAKMT_OBJ_HOST_MEM && obj->type != VHSAKMT_OBJ_QUEUE_MEM))
      return -EINVAL;
   if (obj->trap_bound)
      return -EAGAIN;

   if (obj->type == VHSAKMT_OBJ_QUEUE_MEM) {
      if (!vhsakmt_queue_mem_obj_can_remove(obj)) {
         vhsa_dbg("queue mem obj remove skipped, res_id %d, addr %p",
                  obj->base.res_id, obj->bo);
         return -EBUSY;
      }
   }

   ret = vhsakmt_release_registration(ctx, obj);
   if (ret)
      return ret;

   ret = vhsakmt_release_import(ctx, obj);
   if (ret)
      return ret;

   if (!obj->native_allocated && obj->fd >= 0 && obj->base.blob_id == 0) {
      if (obj->bo) {
         if (munmap(obj->bo, obj->base.size))
            return -errno;
         obj->bo = NULL;
         obj->base.size = 0;
      }

      close(obj->fd);
      obj->fd = -1;
      return 0;
   }

   if (vhsakmt_is_scratch_obj(obj)) {
      ret = vhsakmt_unmap_scratch_maps(ctx, obj);
      if (ret) {
         vhsa_err("failed to unmap scratch before VA recycle, addr %p, ret %d",
                  obj->bo, ret);
         return ret == -EAGAIN ? ret : -EBUSY;
      }

      ret = vhsakmt_free_scratch_reserve_mem(ctx, obj);
      if (ret) {
         vhsa_err("failed to recycle scratch VA, addr %p, ret %d",
                  obj->bo, ret);
         return -EBUSY;
      }
      vhsakmt_unregister_scratch_allocation(obj);
   } else {
      if (!obj->native_memory_unmapped) {
         ret = vhsakmt_gpu_unmap(ctx, obj);
         if (ret) {
            vhsa_err("failed to unmap memory %p, size 0x%lx, ret %d",
                     obj->bo, obj->base.size, ret);
            return -EBUSY;
         }
         obj->native_memory_unmapped = true;
      }

      if (!obj->native_memory_freed) {
         ret = vhsakmt_release_backing(ctx, obj);
         if (ret) {
            vhsa_err("failed to free memory %p, size 0x%lx, ret %d",
                     obj->bo, obj->base.size, ret);
            return -EBUSY;
         }
         obj->native_memory_freed = true;
      }

      if (obj->va) {
         if (hsakmt_free_from_vamgr(&VHSA_VAMGR, obj->va)) {
            vhsa_err("failed to free memory from vamgr, address %p", obj->bo);
            return -EINVAL;
         }
      }
   }

   if (obj->fd >= 0) {
      close(obj->fd);
      obj->fd = -1;
   }
   return 0;
}

int
vhsakmt_free_dmabuf_obj(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj)
{
   if (!obj || obj->type != VHSAKMT_OBJ_DMA_BUF)
      return -EINVAL;

   int ret = vhsakmt_release_registration(ctx, obj);
   if (ret)
      return ret;
   ret = vhsakmt_release_import(ctx, obj);
   if (ret)
      return ret;

   if (obj->fd == -1)
      return 0;

   close(obj->fd);
   obj->fd = -1;
   return 0;
}

int
vhsakmt_merge_va_ranges_mremap(struct vhsakmt_context *ctx, void **va,
                               const struct iovec *iov, size_t iov_count, size_t *size)
{
   void *contiguous_va = NULL;
   size_t total_size = 0;
   size_t offset = 0;
   int ret = 0;
   void *result;
   bool va_provided = (va && *va != NULL);

   if (!va || !iov || iov_count == 0 || !size)
      return -EINVAL;

   for (size_t i = 0; i < iov_count; i++) {
      if (!iov[i].iov_base || !iov[i].iov_len ||
          (uintptr_t)iov[i].iov_base % vhsakmt_page_size() ||
          iov[i].iov_len % vhsakmt_page_size() ||
          iov[i].iov_len > SIZE_MAX - total_size)
         return -EINVAL;
      total_size += iov[i].iov_len;
   }

   if (va_provided)
      contiguous_va = *va;
   else {
            contiguous_va = mmap(NULL, total_size, PROT_NONE,
                        MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
      if (contiguous_va == MAP_FAILED) {
         vhsa_err("failed to allocate contiguous VA space, size 0x%lx: %s",
                  total_size, strerror(errno));
         return -ENOMEM;
      }
   }

   for (size_t i = 0; i < iov_count; i++) {
            result = mremap(iov[i].iov_base, 0, iov[i].iov_len,
                     MREMAP_MAYMOVE | MREMAP_FIXED, (char *)contiguous_va + offset);

      if (result == MAP_FAILED) {
         vhsa_err("mremap failed for region %zu (src=%p, dst=%p, size=0x%lx): %s", i,
                  iov[i].iov_base, (char *)contiguous_va + offset, iov[i].iov_len,
                  strerror(errno));
         if (!va_provided)
            munmap(contiguous_va, total_size);
         ret = -EFAULT;
         goto cleanup;
      }

      offset += iov[i].iov_len;
   }

   *va = contiguous_va;
   *size = total_size;
   return 0;

cleanup:
   return ret;
}

static int
vhsakmt_alloc_memory(struct vhsakmt_context *ctx, struct vhsakmt_ccmd_memory_req *req,
                     void **MemoryAddress)
{
   int ret = 0;
   uint32_t map_info = VIRGL_RENDERER_MAP_CACHE_CACHED;
   struct vhsakmt_object *obj;

   if (!req->alloc_args.SizeInBytes ||
       req->alloc_args.SizeInBytes % vhsakmt_page_size() ||
       (req->alloc_args.MemFlags.ui32.NoAddress &&
        (req->alloc_args.MemFlags.ui32.OnlyAddress ||
         req->alloc_args.MemFlags.ui32.Scratch)) ||
       !vhsakmt_context_blob_id_valid(ctx, req->blob_id)) {
      vhsa_err("invalid blob_id %ld", req->blob_id);
      return -EINVAL;
   }

   obj = vhsakmt_context_object_create(NULL, req->alloc_args.MemFlags.Value,
                                       req->alloc_args.SizeInBytes, VHSAKMT_OBJ_HOST_MEM);
   if (!obj)
      return -ENOMEM;
   struct vhsakmt_usage charge = {
      .objects = 1,
      .memory_bytes = req->alloc_args.MemFlags.ui32.Scratch ||
                            req->alloc_args.MemFlags.ui32.OnlyAddress
                         ? 0
                         : req->alloc_args.SizeInBytes,
      .va_bytes =
         req->alloc_args.MemFlags.ui32.NoAddress ? 0 : req->alloc_args.SizeInBytes,
   };
   if (!vhsakmt_object_charge(ctx, obj, &charge)) {
      free(obj);
      return -EDQUOT;
   }

   HsaMemFlags flags = req->alloc_args.MemFlags;
   uint64_t alignment = MAX2(req->alloc_args.Alignment, 1ULL << 16);
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, req->alloc_args.PreferredNode);
   bool vram = node && vhsakmt_device_is_gpu_node(node) && flags.ui32.NonPaged &&
               !flags.ui32.GTTAccess;

   if (vram && !flags.ui32.Scratch && !flags.ui32.OnlyAddress)
      alignment = MAX2(alignment, (uint64_t)vhsakmt_page_size() << 9);
   req->alloc_args.MemFlags.ui32.FixedAddress = 0;
   if (!node || (req->alloc_args.Alignment & (req->alloc_args.Alignment - 1)) ||
       flags.ui32.AQLQueueMemory ||
       (flags.ui32.Scratch &&
        (!vhsakmt_device_is_gpu_node(node) || node->scratch_base ||
         req->alloc_args.SizeInBytes % (1ULL << 16)))) {
      ret = -EINVAL;
   } else {
      /*
       * NoAddress objects also take a VA range, used only as an opaque
       * handle, so the guest never sees the host CPU mapping.
       */
      obj->va = hsakmt_alloc_from_vamgr_aligned(&VHSA_VAMGR,
                                                req->alloc_args.SizeInBytes, alignment);
      if (!obj->va)
         ret = -ENOMEM;
      if (!ret && (flags.ui32.Scratch || flags.ui32.OnlyAddress)) {
         /* Scratch backing is mapped later in the execution VM. */
         obj->reservation_only = true;
         *MemoryAddress = (void *)(uintptr_t)obj->va;
         if (flags.ui32.Scratch) {
            node->scratch_base = *MemoryAddress;
         } else {
            /* A mappable blob needs a host identity; fmm also returns PROT_NONE. */
            *MemoryAddress = mmap(NULL, req->alloc_args.SizeInBytes, PROT_NONE,
                                  MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE, -1, 0);
            if (*MemoryAddress == MAP_FAILED) {
               *MemoryAddress = NULL;
               ret = -ENOMEM;
            }
         }
      } else if (!ret) {
         ret = vhsakmt_exec_alloc(ctx, obj, req->alloc_args.PreferredNode, flags, vram);
         if (!ret)
            *MemoryAddress = obj->exec_bo.cpu;
         else if (obj->exec_owned)
            ret = -EOWNERDEAD;
      }
      if (ret && ret != -EOWNERDEAD && obj->va) {
         hsakmt_free_from_vamgr(&VHSA_VAMGR, obj->va);
         obj->va = 0;
      }
   }
   if (vram)
      map_info = VIRGL_RENDERER_MAP_CACHE_WC;

   if (ret == -EOWNERDEAD) {
      obj->cleanup_blocked = true;
      vhsakmt_context_object_set_blob_id(ctx, obj, req->blob_id);
      vhsakmt_object_cleanup_failed(obj);
      return ret;
   }
   if (ret) {
      vhsakmt_object_uncharge(obj);
      free(obj);
      return ret;
   }

   obj->bo = *MemoryAddress;
   obj->native_allocated = true;
   obj->flags = req->alloc_args.MemFlags.Value;
   obj->map_info = map_info;

   if (req->alloc_args.MemFlags.ui32.Scratch)
      vhsakmt_register_scratch_allocation(ctx, obj);

   vhsakmt_context_object_set_blob_id(ctx, obj, req->blob_id);

   if (req->alloc_args.MemFlags.ui32.Scratch) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, req->alloc_args.PreferredNode);
      struct kfd_ioctl_set_scratch_backing_va_args args = {
         .gpu_id = node->node_props.KFDGpuID, .va_addr = obj->va >> 16,
      };
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_SCRATCH_BACKING_VA, &args);
      if (ret) {
         vhsakmt_context_free_object(&ctx->base, &obj->base);
         *MemoryAddress = NULL;
         return ret;
      }
   }
   *MemoryAddress = (void *)(uintptr_t)vhsakmt_memory_address(obj);
   return 0;
}

static struct vhsakmt_object *
vhsakmt_memory_object_at(struct vhsakmt_context *ctx, uint64_t address)
{
   struct vhsakmt_object *obj = NULL;
   struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};

   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *candidate = entry->data;

         if (vhsakmt_memory_address(candidate) != address)
            continue;
         if (candidate->type == VHSAKMT_OBJ_SCRATCH_MAP_MEM)
            return candidate;
         if (candidate->type == VHSAKMT_OBJ_HOST_MEM ||
             candidate->type == VHSAKMT_OBJ_QUEUE_MEM ||
             candidate->type == VHSAKMT_OBJ_USERPTR)
            obj = candidate;
      }
   }
   return obj;
}

static struct vhsakmt_object *
vhsakmt_memory_range_object(struct vhsakmt_context *ctx, uint64_t address, uint64_t size)
{
   struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};

   if (ctx->destroying || vhsakmt_device_backend()->quarantined)
      return NULL;
   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *obj = entry->data;
         uint64_t base = vhsakmt_memory_address(obj);
         HsaMemFlags flags = {.Value = obj->flags};

          if (obj->guest_removed || !obj->bo || obj->registration_releasing ||
             obj->cleanup_failed || obj->native_memory_freed ||
             (obj->userptr_alias && !obj->userptr_registered) ||
             (obj->type != VHSAKMT_OBJ_HOST_MEM &&
              obj->type != VHSAKMT_OBJ_QUEUE_MEM &&
              obj->type != VHSAKMT_OBJ_USERPTR &&
              obj->type != VHSAKMT_OBJ_SCRATCH_MAP_MEM))
            continue;
         if ((obj->type == VHSAKMT_OBJ_HOST_MEM || obj->type == VHSAKMT_OBJ_QUEUE_MEM) &&
             flags.ui32.NoAddress)
            continue;
         if (address >= base && address - base < obj->base.size &&
             size <= obj->base.size - (address - base))
            return obj;
      }
   }
   return NULL;
}

static int
vhsakmt_map_scratch_backing(struct vhsakmt_context *ctx, struct vhsakmt_object *scratch,
                             uint64_t address, uint64_t size, uint64_t blob_id)
{
   struct vhsakmt_object *obj;
   HsaMemFlags flags = {0};
   uint32_t node_id;
   int ret;

   if (!size || address % (1ULL << 16) || size % (1ULL << 16) ||
       !vhsakmt_range_in_scratch(address, size, scratch) ||
       !vhsakmt_is_scratch_obj(scratch) ||
       !vhsakmt_context_blob_id_valid(ctx, blob_id))
      return -EINVAL;

   list_for_each_entry(struct vhsakmt_object, map, &scratch->scratch_maps,
                       scratch_map_link)
   {
      uint64_t start = vhsakmt_memory_address(map);

      if (address < start + map->base.size && start < address + size)
         return -EEXIST;
   }
   for (node_id = 0; node_id < HSAKMT_NODE_COUNT(ctx); node_id++) {
      if (HSAKMT_GET_NODE(ctx, node_id)->scratch_base == scratch->bo)
         break;
   }
   if (node_id == HSAKMT_NODE_COUNT(ctx))
      return -EINVAL;

   flags.ui32.NonPaged = 1;
   flags.ui32.CoarseGrain = 1;
   obj =
      vhsakmt_context_object_create(NULL, flags.Value, size, VHSAKMT_OBJ_SCRATCH_MAP_MEM);
   if (!obj)
      return -ENOMEM;
   struct vhsakmt_usage charge = {.objects = 1, .memory_bytes = size};
   if (!vhsakmt_object_charge(ctx, obj, &charge)) {
      free(obj);
      return -EDQUOT;
   }
   obj->va = address;
   ret = vhsakmt_exec_alloc(ctx, obj, node_id, flags, true);
   if (ret && !obj->exec_owned) {
      vhsakmt_object_uncharge(obj);
      free(obj);
      return ret;
   }
   obj->bo = obj->exec_bo.cpu;
   obj->native_allocated = true;
   obj->gpu_mapped = true;
   if (ret) {
      obj->cleanup_blocked = true;
      vhsakmt_context_object_set_blob_id(ctx, obj, blob_id);
      vhsakmt_object_cleanup_failed(obj);
      return -EOWNERDEAD;
   }
   ret = vhsakmt_kfd_bo_map(ctx, &obj->exec_bo);
   if (!ret)
      ret = vhsakmt_link_scratch_map(ctx, obj);
   vhsakmt_context_object_set_blob_id(ctx, obj, blob_id);
   if (ret)
      vhsakmt_context_free_object(&ctx->base, &obj->base);
   return ret;
}

struct vhsakmt_object *
vhsakmt_trap_memory_object(struct vhsakmt_context *ctx, uint64_t address,
                           uint64_t size, uint32_t node_id, bool writable)
{
   struct vhsakmt_object *obj;
   HsaMemFlags flags;

   if (!address || !size || size > UINT64_MAX - address)
      return NULL;
   obj = vhsakmt_memory_range_object(ctx, address, size);
   if (!obj || obj->owner_ctx != ctx || !obj->native_allocated || obj->cleanup_blocked ||
       (obj->type != VHSAKMT_OBJ_HOST_MEM && obj->type != VHSAKMT_OBJ_QUEUE_MEM))
      return NULL;
   flags.Value = obj->flags;
   if (flags.ui32.NoAddress || flags.ui32.OnlyAddress || flags.ui32.Scratch ||
       (writable && flags.ui32.ReadOnly))
      return NULL;
   if (!obj->exec_owned || !(obj->exec_bo.mapped_nodes & vhsakmt_node_bit(node_id)))
      return NULL;
   return obj;
}

int
vhsakmt_ccmd_memory(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr)
{
   struct vhsakmt_ccmd_memory_req *req = to_vhsakmt_ccmd_memory_req(hdr);
   struct vhsakmt_context *ctx = to_vhsakmt_context(bctx);
   struct vhsakmt_ccmd_memory_rsp *rsp = NULL;
   unsigned rsp_len = sizeof(*rsp);

   VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
   if (!rsp)
      return -ENOMEM;

   switch (req->type) {
   case VHSAKMT_CCMD_MEMORY_ALLOC: {
      void *MemoryAddress = NULL;
      rsp->ret = vhsakmt_alloc_memory(ctx, req, &MemoryAddress);
      if (rsp->ret == -EDQUOT)
         rsp->ret = HSAKMT_STATUS_OUT_OF_RESOURCES;
      rsp->memory_handle = (uint64_t)MemoryAddress;
      vhsa_dbg("alloc memory node %d, addr %p, size 0x%lx, flags 0x%x, ret %d",
               req->alloc_args.PreferredNode, MemoryAddress, req->alloc_args.SizeInBytes,
               req->alloc_args.MemFlags.Value, rsp->ret);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_MAP_TO_GPU_NODES: {
      struct vhsakmt_object *obj = vhsakmt_memory_range_object(
         ctx, req->map_to_GPU_nodes_args.MemoryAddress,
         req->map_to_GPU_nodes_args.MemorySizeInBytes);
      if (!obj ||
          !vhsakmt_payload_fits(hdr, sizeof(*req),
                                req->map_to_GPU_nodes_args.NumberOfNodes,
                                sizeof(HSAuint32), VHSAKMT_MEMORY_MAX_NODES)) {
         rsp->ret = -EINVAL;
         break;
      }
      if (vhsakmt_native_only_mapping(obj)) {
         HSAuint64 AlternateVAGPU = 0;
         uint64_t native_address = (uintptr_t)obj->bo +
            req->map_to_GPU_nodes_args.MemoryAddress - vhsakmt_memory_address(obj);

         rsp->ret = HSAKMT_CALL(hsaKmtMapMemoryToGPUNodes)(
            HSAKMT_CTX_ARG(ctx)(void *)(uintptr_t)native_address,
            req->map_to_GPU_nodes_args.MemorySizeInBytes, &AlternateVAGPU,
            req->map_to_GPU_nodes_args.MemMapFlags,
            req->map_to_GPU_nodes_args.NumberOfNodes, (HSAuint32 *)req->payload);
         if (!rsp->ret && obj->userptr_registered)
            obj->userptr_unmapped = false;
         rsp->alternate_vagpu = AlternateVAGPU;
         break;
      }
      rsp->ret = vhsakmt_exec_map_nodes(ctx, obj, req->payload,
                                        req->map_to_GPU_nodes_args.NumberOfNodes);
      rsp->alternate_vagpu = req->map_to_GPU_nodes_args.MemoryAddress;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_FREE: {
      struct vhsakmt_object *obj =
         vhsakmt_memory_object_at(ctx, req->free_args.MemoryAddress);

      if (!obj || (obj->type != VHSAKMT_OBJ_HOST_MEM &&
                   obj->type != VHSAKMT_OBJ_QUEUE_MEM) ||
          obj->base.size != req->free_args.SizeInBytes) {
         rsp->ret = -EINVAL;
         break;
      }
      if (obj->resource_refs || obj->queue_obj || obj->trap_bound) {
         rsp->ret = -EBUSY;
         break;
      }

      uint32_t res_id = obj->base.res_id;
      uint32_t blob_id = obj->base.blob_id;
      obj->owner_ctx = ctx;
      obj->guest_removed = true;
      ctx->teardown_error = 0;
      vhsakmt_context_free_object(&ctx->base, &obj->base);
      struct hash_entry *res_entry = hash_table_search(ctx->base.resource_table, res_id);
      struct hash_entry *blob_entry = hash_table_search(ctx->base.blob_table, blob_id);
      if ((res_entry && res_entry->data == obj) ||
          (blob_entry && blob_entry->data == obj))
         rsp->ret = ctx->teardown_error ? ctx->teardown_error : -EBUSY;
      else
         rsp->ret = 0;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_UNMAP_TO_GPU: {
      struct vhsakmt_object *obj = vhsakmt_memory_object_at(ctx, req->MemoryAddress);

      if (!obj || obj->guest_removed || ctx->destroying || obj->registration_releasing ||
          obj->trap_bound || (obj->userptr_alias && !obj->userptr_registered)) {
         rsp->ret = -EINVAL;
         break;
      }
      if (obj->type == VHSAKMT_OBJ_SCRATCH_MAP_MEM && obj->resource_refs) {
         rsp->ret = -EBUSY;
         break;
      }
      rsp->ret = vhsakmt_gpu_unmap(ctx, obj);
      if (!rsp->ret) {
         if (obj->userptr_registered)
            obj->userptr_unmapped = true;
         vhsakmt_mark_scratch_maps_unmapped(ctx, req->MemoryAddress);
      }
      break;
   }
   case VHSAKMT_CCMD_MEMORY_AVAIL_MEM: {
      /* Frees the guest already submitted may still be queued on the worker. */
      vhsakmt_worker_drain();
      rsp->ret = HSAKMT_CALL(hsaKmtAvailableMemory)(HSAKMT_CTX_ARG(ctx)
                                                     req->Node, &rsp->available_bytes);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_MAP_MEM_TO_GPU: {
      struct vhsakmt_object *memory = vhsakmt_memory_range_object(
         ctx, req->map_to_GPU_args.MemoryAddress, req->map_to_GPU_args.MemorySizeInBytes);
      if (!memory) {
         rsp->ret = -EINVAL;
         break;
      }
      if (req->map_to_GPU_args.need_create_bo) {
         rsp->ret = vhsakmt_map_scratch_backing(ctx, memory,
                                                req->map_to_GPU_args.MemoryAddress,
                                                req->map_to_GPU_args.MemorySizeInBytes,
                                                req->blob_id);
      } else if (vhsakmt_native_only_mapping(memory)) {
         HSAuint64 AlternateVAGPU = 0;
         uint64_t native_address = (uintptr_t)memory->bo +
            req->map_to_GPU_args.MemoryAddress - vhsakmt_memory_address(memory);

         rsp->ret = HSAKMT_CALL(hsaKmtMapMemoryToGPU)(HSAKMT_CTX_ARG(ctx)
            (void *)(uintptr_t)native_address, req->map_to_GPU_args.MemorySizeInBytes,
            &AlternateVAGPU);
         if (!rsp->ret && memory->userptr_registered)
            memory->userptr_unmapped = false;
         rsp->alternate_vagpu = AlternateVAGPU;
         break;
      } else {
         rsp->ret = vhsakmt_exec_map_default(ctx, memory);
      }
      if (!rsp->ret)
         rsp->alternate_vagpu = req->map_to_GPU_args.MemoryAddress;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_REG_MEM_WITH_FLAG: {
      struct vhsakmt_object *obj = NULL;
#ifndef VHSA_REGISTER_RANGES
      void *contiguous_va = NULL;
      size_t total_size = 0;
#endif
      VHSA_CHECK_VA(req->reg_mem_with_flag.MemoryAddress);

      obj = vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj) {
         vhsa_err("register memory: object not found, res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

       HsaMemFlags flags = {.Value = obj->flags};
          if (ctx->destroying || obj->guest_removed || obj->userptr_registered ||
             obj->cleanup_failed || obj->native_memory_freed ||
             vhsakmt_device_backend()->quarantined ||
            (obj->owner_ctx && obj->owner_ctx != ctx) ||
          (obj->type != VHSAKMT_OBJ_USERPTR && obj->type != VHSAKMT_OBJ_HOST_MEM &&
           obj->type != VHSAKMT_OBJ_QUEUE_MEM) ||
          ((obj->type == VHSAKMT_OBJ_HOST_MEM || obj->type == VHSAKMT_OBJ_QUEUE_MEM) &&
          flags.ui32.NoAddress) ||
          vhsakmt_memory_address(obj) != req->reg_mem_with_flag.MemoryAddress ||
          obj->base.size != req->reg_mem_with_flag.MemorySizeInBytes) {
         rsp->ret = -EINVAL;
         break;
      }

      if (obj->res && obj->res->readonly &&
          !req->reg_mem_with_flag.MemFlags.ui32.ReadOnly) {
         rsp->ret = HSAKMT_STATUS_INVALID_PARAMETER;
         break;
      }

      if (obj->reservation_only) {
         rsp->ret = -EINVAL;
         break;
      }
      if (obj->exec_owned) {
         /* Already backed by the execution process; no native registration. */
         obj->owner_ctx = ctx;
         obj->registered_address = obj->bo;
         obj->userptr_registered = true;
         obj->registration_releasing = false;
         obj->userptr_unmapped = false;
         obj->userptr_deregistered = false;
         rsp->ret = 0;
         break;
      }

      if (obj->userptr_alias) {
         if (obj->userptr_registered ||
             (uintptr_t)obj->bo != req->reg_mem_with_flag.MemoryAddress ||
             obj->base.size != req->reg_mem_with_flag.MemorySizeInBytes) {
            rsp->ret = -EINVAL;
            break;
         }
         rsp->ret = HSAKMT_CALL(hsaKmtRegisterMemoryWithFlags)(
            HSAKMT_CTX_ARG(ctx) obj->bo, obj->base.size, req->reg_mem_with_flag.MemFlags);
         if (!rsp->ret) {
            obj->owner_ctx = ctx;
            obj->registered_address = obj->bo;
            obj->userptr_registered = true;
            obj->registration_releasing = false;
            obj->userptr_unmapped = false;
            obj->userptr_deregistered = false;
         }
         break;
      }

      if (obj && obj->iov && obj->iov_count) {
#ifdef VHSA_REGISTER_RANGES
         munmap(obj->bo, obj->base.size);
         rsp->ret = HSAKMT_CALL(hsaKmtRegisterMemoryRangesWithFlags)(
            HSAKMT_CTX_ARG(ctx) obj->bo, (HsaMemoryRange *)obj->iov, obj->iov_count,
            req->reg_mem_with_flag.MemFlags);
#else
         contiguous_va = obj->bo;
         rsp->ret = vhsakmt_merge_va_ranges_mremap(ctx, &contiguous_va, obj->iov,
                                                   obj->iov_count, &total_size);
         if (rsp->ret) {
             vhsa_err("failed to merge VA ranges: %d", rsp->ret);
             break;
         }

         rsp->ret = HSAKMT_CALL(hsaKmtRegisterMemoryWithFlags)(
            HSAKMT_CTX_ARG(ctx) contiguous_va, total_size,
            req->reg_mem_with_flag.MemFlags);

         if (rsp->ret == 0) {
            obj->bo = contiguous_va;
            obj->base.size = total_size;
         } else {
            vhsa_err("failed to register contiguous memory: %d", rsp->ret);
            if (contiguous_va != obj->bo)
               munmap(contiguous_va, total_size);
         }
#endif
      } else
         rsp->ret = HSAKMT_CALL(hsaKmtRegisterMemoryWithFlags)(
            HSAKMT_CTX_ARG(ctx) obj->bo, req->reg_mem_with_flag.MemorySizeInBytes,
            req->reg_mem_with_flag.MemFlags);

      if (!rsp->ret) {
         obj->owner_ctx = ctx;
         obj->registered_address = obj->bo;
         obj->userptr_registered = true;
         obj->registration_releasing = false;
         obj->userptr_unmapped = false;
         obj->userptr_deregistered = false;
      }
      break;
   }
   case VHSAKMT_CCMD_MEMORY_DEREG_MEM: {
      struct vhsakmt_object *obj =
         vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj || obj->owner_ctx != ctx || obj->guest_removed || ctx->destroying ||
          !obj->userptr_registered || !obj->registered_address ||
          (obj->va ? obj->va : (uintptr_t)obj->registered_address) !=
             req->MemoryAddress ||
          (obj->type != VHSAKMT_OBJ_USERPTR && obj->type != VHSAKMT_OBJ_DMA_BUF &&
           obj->type != VHSAKMT_OBJ_HOST_MEM && obj->type != VHSAKMT_OBJ_QUEUE_MEM)) {
         rsp->ret = -EINVAL;
         break;
      }
      if (obj->queue_obj || obj->trap_bound) {
         rsp->ret = -EBUSY;
         break;
      }
      rsp->ret = vhsakmt_release_registration(ctx, obj);
      if (!rsp->ret && obj->type == VHSAKMT_OBJ_DMA_BUF)
         vhsakmt_context_free_object(&ctx->base, &obj->base);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_MAP_USERPTR: {
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
        memset(&rsp->map_userptr_rsp, 0, sizeof(rsp->map_userptr_rsp));
        if (obj && obj->owner_ctx == ctx && !ctx->destroying && !obj->guest_removed &&
            !obj->registration_releasing && obj->bo &&
            (obj->type == VHSAKMT_OBJ_HOST_MEM || obj->type == VHSAKMT_OBJ_QUEUE_MEM ||
             obj->type == VHSAKMT_OBJ_USERPTR ||
             obj->type == VHSAKMT_OBJ_SCRATCH_MAP_MEM)) {
           rsp->map_userptr_rsp.userptr_handle = vhsakmt_memory_address(obj);
           rsp->map_userptr_rsp.npfns = obj->base.size;
           rsp->ret = 0;
           break;
        }

      vhsa_err("cannot find userptr BO, invalid res_id %d", req->res_id);
      rsp->ret = -EINVAL;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_EXPORT_DMABUF: {
      rsp->export_dmabuf_rsp.dmabuf_fd = -1;
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj) {
         vhsa_err("cannot find BO for export dmabuf, invalid res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      if (obj->exported && obj->fd != -1) {
         rsp->export_dmabuf_rsp.offset = obj->export_offset;
         rsp->ret = 0;
         break;
      }

      if (!obj->exec_owned || obj->owner_ctx != ctx || obj->guest_removed ||
          req->export_dmabuf_args.MemorySizeInBytes > obj->base.size) {
         rsp->ret = -EINVAL;
         break;
      }
      rsp->export_dmabuf_rsp.offset = 0;
      rsp->ret = vhsakmt_kfd_bo_export(ctx, &obj->exec_bo, &obj->fd);

      if (!rsp->ret) {
         obj->export_offset = rsp->export_dmabuf_rsp.offset;
         obj->exported = true;
      }

      vhsa_dbg("ExportDMABuf: MemoryAddress=%p, MemorySizeInBytes=0x%lx, dmabuf_fd=%d, "
               "offset=0x%lx, ret=%d",
               (void *)req->export_dmabuf_args.MemoryAddress,
               req->export_dmabuf_args.MemorySizeInBytes, obj->fd,
               rsp->export_dmabuf_rsp.offset, rsp->ret);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_AMDGPU_IMPORT: {
      uint64_t device_id = req->amdgpu_import_args.device_id;
      amdgpu_device_handle device = vhsakmt_context_get_drm_device(ctx, device_id);
      struct amdgpu_bo_import_result output = {0};
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      memset(&rsp->amdgpu_import_rsp, 0, sizeof(rsp->amdgpu_import_rsp));
        if (hdr->len != sizeof(*req) || !device ||
          req->amdgpu_import_args.type != amdgpu_bo_handle_type_dma_buf_fd ||
          !obj || obj->owner_ctx != ctx || obj->guest_removed ||
          obj->registration_releasing) {
         vhsa_err("cannot find BO for amdgpu import, invalid res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

        if (!obj->exported || obj->fd < 0 || obj->cleanup_failed ||
           vhsakmt_device_backend()->quarantined) {
         vhsa_err("BO dmabuf not exported yet, res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }
      if (obj->import_handle && obj->imported && !obj->exec_import_handle &&
          obj->import_device_id == device_id && obj->import_refs < UINT32_MAX) {
         obj->import_refs++;
         rsp->amdgpu_import_rsp.output.alloc_size = obj->import_size;
         rsp->ret = 0;
         break;
      }
      if (obj->import_handle || obj->exec_import_handle || obj->imported) {
         rsp->ret = -EALREADY;
         break;
      }
      /*
       * The execution process already tracks exec-owned BOs. A KFD import of
       * any same-device KFD BO would share and later double-delete its handle.
       */
      if (!obj->exec_owned) {
         rsp->ret = -EOPNOTSUPP;
         break;
      }

      rsp->ret = amdgpu_bo_import(
           device,
          amdgpu_bo_handle_type_dma_buf_fd,
          obj->fd,
          &output);

      if (!rsp->ret) {
         obj->import_handle = output.buf_handle;
         obj->import_size = output.alloc_size;
         obj->import_device_id = device_id;
         obj->import_refs = 1;
         obj->imported = true;
         rsp->amdgpu_import_rsp.output.alloc_size = output.alloc_size;
      }

      vhsa_dbg("AMDGPU Import: device_id=%" PRIu64 ", res_id=%u, size=0x%lx, ret=%d",
               device_id, req->res_id, rsp->amdgpu_import_rsp.output.alloc_size,
               rsp->ret);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_AMDGPU_EXPORT: {
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj) {
         vhsa_err("cannot find BO for amdgpu export, invalid res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      if (obj->import_handle == 0) {
         vhsa_err("amdgpu bo not imported yet, res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      rsp->ret = amdgpu_bo_export(
          obj->import_handle,
          req->amdgpu_export_args.type,
          &rsp->shared_handle);
      vhsa_dbg("AMDGPU Export: buf_handle=0x%lx, type=%u, shared_handle=%u, ret=%d",
               req->amdgpu_export_args.buf_handle, req->amdgpu_export_args.type,
               rsp->shared_handle, rsp->ret);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_AMDGPU_VA_OP: {
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      struct vhsakmt_va_op_mapping *mapping = NULL;
      uint64_t address = req->amdgpu_va_op_args.addr;
      uint64_t size = req->amdgpu_va_op_args.size;
      uint64_t offset = req->amdgpu_va_op_args.offset;
      bool map = req->amdgpu_va_op_args.ops == AMDGPU_VA_OP_MAP;
      struct vhsakmt_usage charge = { .mappings = 1, .va_bytes = size };

      rsp->ret = 0;
      if (!obj || obj->owner_ctx != ctx || !obj->accounted || !obj->import_handle ||
          !obj->imported || ctx->destroying || obj->guest_removed ||
          obj->registration_releasing || !size || address % vhsakmt_page_size() ||
          size % vhsakmt_page_size() || size > UINT64_MAX - address ||
          offset > obj->import_size || size > obj->import_size - offset ||
          (!map && req->amdgpu_va_op_args.ops != AMDGPU_VA_OP_UNMAP)) {
         rsp->ret = -EINVAL;
         break;
      }

      list_for_each_entry(struct vhsakmt_va_op_mapping, existing, &obj->va_op_mappings,
                          link)
      {
         if (map && address < existing->addr + existing->size &&
             existing->addr < address + size) {
            rsp->ret = -EEXIST;
            break;
         }
         if (!map && existing->addr == address && existing->size == size)
            mapping = existing;
      }
      if (rsp->ret)
         break;
      if (map) {
         mapping = calloc(1, sizeof(*mapping));
         if (!mapping) {
            rsp->ret = -ENOMEM;
            break;
         }
         if (!vhsakmt_quota_reserve(ctx, &charge)) {
            free(mapping);
            rsp->ret = -EDQUOT;
            break;
         }
         mapping->addr = address;
         mapping->size = size;
      } else if (!mapping) {
         rsp->ret = -ENOENT;
         break;
      }
      if (!map) {
         rsp->ret = vhsakmt_object_cleanup_ready(obj);
         if (rsp->ret)
            break;
      }

      rsp->ret = amdgpu_bo_va_op(
          obj->import_handle,
          req->amdgpu_va_op_args.offset,
          req->amdgpu_va_op_args.size,
          req->amdgpu_va_op_args.addr,
          req->amdgpu_va_op_args.flags,
          req->amdgpu_va_op_args.ops);
      vhsa_dbg("AMDGPU VA OP: bo=%p, offset=0x%lx, size=0x%lx, addr=0x%lx, flags=0x%lx, "
               "ops=%u, ret=%d",
               (void *)obj->import_handle, req->amdgpu_va_op_args.offset,
               req->amdgpu_va_op_args.size, req->amdgpu_va_op_args.addr,
               req->amdgpu_va_op_args.flags, req->amdgpu_va_op_args.ops, rsp->ret);

      int sync = rsp->ret ? 0 : vhsakmt_kfd_sync_vm(ctx, obj->import_device_id - 1);

      if (!rsp->ret && map) {
         list_addtail(&mapping->link, &obj->va_op_mappings);
      } else if (map || !rsp->ret) {
         if (!map)
            list_del(&mapping->link);
         vhsakmt_quota_release(ctx, &charge);
         free(mapping);
      } else {
         vhsakmt_object_cleanup_failed(obj);
      }
      /* A failed barrier stays pending and is retried before any release. */
      if (sync)
         rsp->ret = sync;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_AMDGPU_BO_FREE: {
      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->res_id);
      if (!obj) {
         vhsa_err("cannot find BO for amdgpu bo free, invalid res_id %d", req->res_id);
         rsp->ret = -EINVAL;
         break;
      }

      if (!obj->import_handle || !obj->imported) {
         vhsa_err("amdgpu bo not imported yet, res_id %d", req->res_id);
         rsp->ret = 0;
         break;
      }
      if (obj->import_refs > 1) {
         obj->import_refs--;
         rsp->ret = 0;
         break;
      }

      rsp->ret = vhsakmt_object_cleanup_ready(obj);
      if (rsp->ret)
         break;
      rsp->ret = vhsakmt_release_import(ctx, obj);
      if (rsp->ret)
         vhsakmt_object_cleanup_failed(obj);
      vhsa_dbg("AMDGPU BO Free: bo=0x%lx, ret=%d", req->buf_handle, rsp->ret);
      break;
   }
   case VHSAKMT_CCMD_MEMORY_SHARE_MEMORY: {
      memset(&rsp->share_memory_rsp, 0, sizeof(rsp->share_memory_rsp));
      rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_REGISTER_SHARED_HANDLE: {
      if (!vhsakmt_payload_fits(hdr, sizeof(*req),
                                req->register_shared_handle_args.NumberOfNodes,
                                sizeof(HSAuint32), VHSAKMT_MEMORY_MAX_NODES)) {
         rsp->ret = HSAKMT_STATUS_INVALID_PARAMETER;
         break;
      }

      memset(&rsp->register_shared_handle_rsp, 0,
             sizeof(rsp->register_shared_handle_rsp));
      rsp->ret = -EOPNOTSUPP;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_SET_MEM_POLICY: {
      rsp->ret = HSAKMT_STATUS_NOT_SUPPORTED;
      break;
   }
   case VHSAKMT_CCMD_MEMORY_SVM_GET_ATTR:
   case VHSAKMT_CCMD_MEMORY_SVM_SET_ATTR:
      rsp->ret = -EOPNOTSUPP;
      break;
   default:
      vhsa_err("unsupported memory CMD %d", req->type);
   }

   if (rsp->ret)
      vhsa_err("memory command failed, type %d, ret %d", req->type, rsp->ret);

   return 0;
}

int
vhsakmt_ccmd_gl_inter(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr)
{
   const struct vhsakmt_ccmd_gl_inter_req *req = to_vhsakmt_ccmd_gl_inter_req(hdr);
   struct vhsakmt_context *ctx = to_vhsakmt_context(bctx);
   struct vhsakmt_ccmd_gl_inter_rsp *rsp = NULL;
   size_t rsp_len = sizeof(*rsp);

   switch (req->type) {
   case VHSAKMT_CCMD_GL_REG_GHD_TO_NODES: {
      HsaGraphicsResourceInfo info = {0};
      HSA_REGISTER_MEM_FLAGS flags;
      int ret = 0;

      if (!vhsakmt_payload_fits(hdr, sizeof(*req),
                                req->reg_ghd_to_nodes.NumberOfNodes,
                                sizeof(HSAuint32), VHSAKMT_MEMORY_MAX_NODES)) {
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = -EINVAL;
         break;
      }

      struct vhsakmt_object *obj =
          vhsakmt_context_get_object_from_res_id(ctx, req->reg_ghd_to_nodes.res_handle);
      if (!obj || obj->type != VHSAKMT_OBJ_DMA_BUF || obj->owner_ctx != ctx ||
          obj->guest_removed || ctx->destroying || obj->fd == -1 ||
          obj->userptr_registered) {
         vhsa_err("GL interop invalid dmabuf, res_id %u",
                  req->reg_ghd_to_nodes.res_handle);
         VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
         rsp->ret = HSAKMT_STATUS_INVALID_HANDLE;
         break;
      }

      /*
       * Registration requires a KFD import of an arbitrary DMA-BUF. If that
       * buffer was exported by any KFD process on the same device, the import
       * shares the exporter's GEM handle and both frees delete it.
       */
      (void)flags;
      (void)info;
      ret = HSAKMT_STATUS_NOT_SUPPORTED;
      VHSA_RSP_ALLOC(ctx, hdr, rsp_len);
      rsp->ret = ret;
      break;
   }

   default:
      vhsa_err("unsupported GL interop command %d", req->type);
      break;
   }

   if (rsp && rsp->ret)
      vhsa_err("GL interop failed, type %d, ret %d", req->type, rsp->ret);

   return 0;
}
