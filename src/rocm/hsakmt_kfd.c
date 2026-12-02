#include "hsakmt_kfd.h"
#include "hsakmt_vm.h"
#include "hsakmt_events.h"
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

int
vhsakmt_kfd_ioctl(struct vhsakmt_context *ctx, unsigned long request, void *args)
{
   int ret;

   if (ctx->exec_fd < 0)
      return -ENODEV;
   do {
      ret = ioctl(ctx->exec_fd, request, args);
   } while (ret < 0 && errno == EINTR);
   return ret < 0 ? -errno : ret;
}

int
vhsakmt_kfd_open(struct vhsakmt_context *ctx)
{
   int ret;

   ctx->exec_fd = open("/dev/kfd", O_RDWR | O_CLOEXEC);
   if (ctx->exec_fd < 0)
      return -errno;
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_CREATE_PROCESS, NULL);
   if (ret)
      return ret;
   struct kfd_ioctl_set_xnack_mode_args xnack = {.xnack_enabled = 0};
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_SET_XNACK_MODE, &xnack);
   if (ret)
      return ret;
   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);
      uint32_t major, minor;
      char path[64];
      int fd;

      if (!node->node_props.KFDGpuID)
         continue;
      snprintf(path, sizeof(path), "/dev/dri/renderD%u", node->node_props.DrmRenderMinor);
      fd = open(path, O_RDWR | O_CLOEXEC);
      if (fd < 0)
         return -errno;
      ret = amdgpu_device_initialize2(fd, false, &major, &minor, &node->exec_device);
      close(fd);
      if (ret)
         return ret;
      struct kfd_ioctl_acquire_vm_args vm = {
         .drm_fd = amdgpu_device_get_fd(node->exec_device),
         .gpu_id = node->node_props.KFDGpuID,
      };
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_ACQUIRE_VM, &vm);
      if (ret)
         return ret;
      /* Uncharged and allocated up front so a barrier cannot hit the quota. */
      node->tlb_sync.va =
         hsakmt_alloc_from_vamgr_aligned(&VHSA_VAMGR, vhsakmt_page_size(), 1ULL << 16);
      if (!node->tlb_sync.va)
         return -ENOMEM;
      ret = vhsakmt_kfd_bo_create(ctx, index, node->tlb_sync.va, vhsakmt_page_size(),
                                  KFD_IOC_ALLOC_MEM_FLAGS_GTT |
                                     KFD_IOC_ALLOC_MEM_FLAGS_WRITABLE,
                                  false, &node->tlb_sync);
      if (!ret)
         ret = vhsakmt_kfd_bo_map(ctx, &node->tlb_sync);
      if (ret)
         return ret;
   }
   return 0;
}

int
vhsakmt_kfd_close(struct vhsakmt_context *ctx)
{
   if (ctx->exec_fd >= 0) {
      close(ctx->exec_fd);
      ctx->exec_fd = -1;
   }
   int ret = vhsakmt_release_event_pages(ctx);
   if (ret)
      return ret;
   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);
      if (!node)
         continue;
      if (node->doorbell_base_addr) {
         if (munmap(node->doorbell_base_addr,
                    MAX2((uint64_t)vhsakmt_page_size(), UINT64_C(8192))))
            return -errno;
         node->doorbell_base_addr = NULL;
      }
      ret = vhsakmt_kfd_free(ctx, &node->tlb_sync);
      if (ret)
         return ret;
      if (node->exec_device) {
         amdgpu_device_deinitialize(node->exec_device);
         node->exec_device = NULL;
      }
   }
   return 0;
}

uint64_t
vhsakmt_kfd_gpu_nodes(struct vhsakmt_context *ctx)
{
   uint64_t nodes = 0;

   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);

      if (node && node->exec_device && vhsakmt_device_is_gpu_node(node))
         nodes |= vhsakmt_node_bit(index);
   }
   return nodes;
}

static int
vhsakmt_kfd_bo_update(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo,
                      uint64_t nodes, bool map)
{
   uint32_t gpu_ids[VHSAKMT_KFD_MAX_NODES], node_ids[VHSAKMT_KFD_MAX_NODES];
   uint32_t count = 0, done;
   int ret;

   for (uint32_t index = 0; index < VHSAKMT_KFD_MAX_NODES; index++) {
      if (!(nodes & vhsakmt_node_bit(index)))
         continue;
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);
      if (!node || !vhsakmt_device_is_gpu_node(node))
         return -EINVAL;
      node_ids[count] = index;
      gpu_ids[count++] = node->node_props.KFDGpuID;
   }
   if (!count)
      return 0;
   if (map) {
      struct kfd_ioctl_map_memory_to_gpu_args args = {
         .handle = bo->handle, .device_ids_array_ptr = (uintptr_t)gpu_ids,
         .n_devices = count,
      };
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_MAP_MEMORY_TO_GPU, &args);
      done = args.n_success;
   } else {
      struct kfd_ioctl_unmap_memory_from_gpu_args args = {
         .handle = bo->handle, .device_ids_array_ptr = (uintptr_t)gpu_ids,
         .n_devices = count,
      };
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_UNMAP_MEMORY_FROM_GPU, &args);
      done = args.n_success;
   }
   /* KFD handles devices in array order; n_success counts the leading ones. */
   for (uint32_t index = 0; index < MIN2(done, count); index++) {
      if (map)
         bo->mapped_nodes |= vhsakmt_node_bit(node_ids[index]);
      else
         bo->mapped_nodes &= ~vhsakmt_node_bit(node_ids[index]);
   }
   if (ret)
      return ret;
   return done == count ? 0 : -EIO;
}

/* Like fmm, @nodes becomes the exact mapping set. */
int
vhsakmt_kfd_bo_map_nodes(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo,
                         uint64_t nodes)
{
   int ret;

   if (!bo->handle || !nodes || (nodes & ~vhsakmt_kfd_gpu_nodes(ctx)))
      return -EINVAL;
   ret = vhsakmt_kfd_bo_update(ctx, bo, bo->mapped_nodes & ~nodes, false);
   if (!ret)
      ret = vhsakmt_kfd_bo_update(ctx, bo, nodes & ~bo->mapped_nodes, true);
   return ret;
}

int
vhsakmt_kfd_bo_map(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo)
{
   uint64_t owner = vhsakmt_node_bit(bo->node_id);

   if (!owner || !bo->handle)
      return -EINVAL;
   return vhsakmt_kfd_bo_update(ctx, bo, owner & ~bo->mapped_nodes, true);
}

int
vhsakmt_kfd_bo_unmap(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo)
{
   if (!bo->mapped_nodes)
      return 0;
   if (ctx->exec_fd < 0) {
      bo->mapped_nodes = 0;
      return 0;
   }
   return vhsakmt_kfd_bo_update(ctx, bo, bo->mapped_nodes, false);
}

int
vhsakmt_kfd_bo_destroy(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo)
{
   int ret;

   /* Closing the execution process released its handles and GPU mappings. */
   if (ctx->exec_fd < 0) {
      bo->mapped_nodes = 0;
      bo->handle = 0;
   }
   ret = vhsakmt_kfd_bo_unmap(ctx, bo);
   if (ret)
      return ret;
   if (bo->handle) {
      struct kfd_ioctl_free_memory_of_gpu_args freed = {.handle = bo->handle};
      ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_FREE_MEMORY_OF_GPU, &freed);
      if (ret)
         return ret;
      bo->handle = 0;
   }
   if (bo->cpu) {
      if (munmap(bo->cpu, bo->size))
         return -errno;
      bo->cpu = NULL;
   }
   return 0;
}

int
vhsakmt_kfd_bo_create(struct vhsakmt_context *ctx, uint32_t node_id, uint64_t va,
                      uint64_t size, uint32_t flags, bool host_access,
                      struct vhsakmt_kfd_bo *bo)
{
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, node_id);
   void *cpu;
   int ret;

   if (!node || !node->exec_device || !node->node_props.KFDGpuID || !size ||
       size % vhsakmt_page_size() || bo->handle || bo->cpu || bo->mapped_nodes)
      return -EINVAL;
   struct kfd_ioctl_alloc_memory_of_gpu_args allocated = {
      .va_addr = va, .size = size, .gpu_id = node->node_props.KFDGpuID, .flags = flags,
   };
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_ALLOC_MEMORY_OF_GPU, &allocated);
   if (ret)
      return ret;
   bo->handle = allocated.handle;
   bo->va = va;
   bo->size = size;
   bo->node_id = node_id;
   /* The mapping also gives inaccessible memory a unique host identity. */
   cpu = mmap(NULL, size, host_access ? PROT_READ | PROT_WRITE : PROT_NONE, MAP_SHARED,
              amdgpu_device_get_fd(node->exec_device), allocated.mmap_offset);
   if (cpu == MAP_FAILED) {
      ret = -errno;
      struct kfd_ioctl_free_memory_of_gpu_args freed = {.handle = bo->handle};
      if (vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_FREE_MEMORY_OF_GPU, &freed))
         return -EOWNERDEAD;
      bo->handle = 0;
      return ret;
   }
   madvise(cpu, size, MADV_DONTFORK);
   bo->cpu = cpu;
   return 0;
}

int
vhsakmt_kfd_bo_export(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo, int *fd)
{
   int ret;

   if (!bo->handle || !fd)
      return -EINVAL;
   struct kfd_ioctl_export_dmabuf_args exported = {
      .handle = bo->handle, .flags = O_CLOEXEC,
   };
   ret = vhsakmt_kfd_ioctl(ctx, AMDKFD_IOC_EXPORT_DMABUF, &exported);
   if (ret)
      return ret;
   *fd = exported.dmabuf_fd;
   return 0;
}

int
vhsakmt_kfd_free(struct vhsakmt_context *ctx, struct vhsakmt_kfd_bo *bo)
{
   int ret = vhsakmt_kfd_bo_destroy(ctx, bo);

   if (ret)
      return ret;
   if (bo->va) {
      ret = hsakmt_free_from_vamgr(&VHSA_VAMGR, bo->va);
      if (ret)
         return ret;
      bo->va = 0;
   }
   if (bo->charged) {
      struct vhsakmt_usage charge = {
         .objects = 1, .memory_bytes = bo->size, .va_bytes = bo->size, .mappings = 1,
      };
      vhsakmt_quota_release(ctx, &charge);
      bo->charged = false;
   }
   return 0;
}

int
vhsakmt_kfd_alloc(struct vhsakmt_context *ctx, uint32_t node_id, uint64_t size,
                   struct vhsakmt_kfd_bo *bo)
{
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, node_id);
   struct vhsakmt_usage charge = {
      .objects = 1, .memory_bytes = size, .va_bytes = size, .mappings = 1,
   };
   uint64_t va;
   int ret;

   if (!node || !node->exec_device || !size || size % vhsakmt_page_size() ||
       bo->handle || bo->va || bo->charged)
      return -EINVAL;
   if (!vhsakmt_quota_reserve(ctx, &charge))
      return -EDQUOT;
   bo->size = size;
   bo->node_id = node_id;
   bo->charged = true;
   va = hsakmt_alloc_from_vamgr_aligned(&VHSA_VAMGR, size, 1ULL << 16);
   if (!va)
      return -ENOMEM;
   bo->va = va;
   ret = vhsakmt_kfd_bo_create(
      ctx, node_id, va, size,
      KFD_IOC_ALLOC_MEM_FLAGS_GTT | KFD_IOC_ALLOC_MEM_FLAGS_WRITABLE |
         KFD_IOC_ALLOC_MEM_FLAGS_EXECUTABLE | KFD_IOC_ALLOC_MEM_FLAGS_COHERENT |
         KFD_IOC_ALLOC_MEM_FLAGS_UNCACHED,
      true, bo);
   if (ret)
      return ret;
   memset(bo->cpu, 0, size);
   return vhsakmt_kfd_bo_map(ctx, bo);
}

/*
 * GEM_VA returns before its page-table update and TLB invalidation complete,
 * and user-mode queues have no submission that waits for them. KFD map and
 * unmap wait for the VM's ordered page-table updates and then flush the
 * process TLB, so remapping a small BO acts as a barrier.
 */
int
vhsakmt_kfd_sync_vm(struct vhsakmt_context *ctx, uint32_t node_id)
{
   struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, node_id);
   int ret;

   if (!node)
      return -EINVAL;
   node->vm_sync_pending = true;
   /* A closed execution process no longer has a VM to synchronize. */
   if (ctx->exec_fd < 0) {
      node->vm_sync_pending = false;
      return 0;
   }
   if (!node->tlb_sync.handle)
      return -ENODEV;
   ret = vhsakmt_kfd_bo_unmap(ctx, &node->tlb_sync);
   if (!ret)
      ret = vhsakmt_kfd_bo_map(ctx, &node->tlb_sync);
   if (!ret)
      node->vm_sync_pending = false;
   return ret;
}

/* Must succeed before memory that was GEM-VA mapped may be released. */
int
vhsakmt_kfd_sync_pending(struct vhsakmt_context *ctx)
{
   for (uint32_t index = 0; index < HSAKMT_NODE_COUNT(ctx); index++) {
      struct vhsakmt_node *node = HSAKMT_GET_NODE(ctx, index);

      if (node && node->vm_sync_pending) {
         int ret = vhsakmt_kfd_sync_vm(ctx, index);
         if (ret)
            return ret;
      }
   }
   return 0;
}
