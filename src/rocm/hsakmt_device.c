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

#include <hsakmt/hsakmt.h>
#include <sys/mman.h>

#include "virgl_context.h"
#include "virglrenderer.h"

#include "util/u_math.h"
#include "hsakmt_virtio_proto.h"
#include "hsakmt_context.h"
#include "hsakmt_device.h"
#include "util/hsakmt_util.h"
#include "hsakmt_vm.h"
#include "hsakmt_query.h"
#include "hsakmt_events.h"
#include "hsakmt_memory.h"
#include "hsakmt_queues.h"
#include "hsakmt_context.h"
#include "vhsakmt_worker.h"
#include "hsakmt_kfd.h"
#include <time.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <stdatomic.h>

#ifdef USE_HSAKMT_CTX_API
static void vhsakmt_device_free_ctx_nodes(struct vhsakmt_context *ctx);
#endif

static struct list_head pending_contexts = {
   .next = &pending_contexts,
   .prev = &pending_contexts,
};

static int
vhsakmt_release_context(struct vhsakmt_context *ctx)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   int ret;

   vhsakmt_worker_drain();
   ret = vhsakmt_runtime_disable(ctx);
   if (ret)
      return ret;
   ret = vhsakmt_kfd_close(ctx);
   if (ret)
      return ret;
#ifdef USE_HSAKMT_CTX_API
   ctx->kfd_ctx = NULL;
   vhsakmt_device_free_ctx_nodes(ctx);
#endif
   if (ctx->context_accounted) {
      pthread_mutex_lock(&b->hsakmt_mutex);
      assert(b->context_count);
      b->context_count--;
      pthread_mutex_unlock(&b->hsakmt_mutex);
   }
   if (!list_is_empty(&ctx->pending_destroy_link))
      list_del(&ctx->pending_destroy_link);
   free((void *)ctx->debug_name);
   free(ctx);
   return 0;
}

uint64_t
vhsakmt_retry_clock(void)
{
   struct timespec now;

   if (clock_gettime(CLOCK_MONOTONIC, &now))
      return 0;
   return (uint64_t)now.tv_sec * 1000000000ULL + now.tv_nsec;
}

static void
vhsakmt_schedule_retry(struct vhsakmt_context *ctx, int ret)
{
   uint64_t delay = 100000000ULL;

   ctx->teardown_error = ret;
   if (ret != -EAGAIN) {
      if (ctx->teardown_retries < 8)
         ctx->teardown_retries++;
      delay <<= MIN2(ctx->teardown_retries, 5);
      if (ctx->teardown_retries == 8)
         fprintf(
            stderr,
            "rocm: context %u quarantined after 8 cleanup failures; backing retained\n",
            ctx->base.base.ctx_id);
   }
   ctx->retry_after_ns = vhsakmt_retry_clock() + delay;
}

static bool
vhsakmt_has_failed_contexts(void)
{
   list_for_each_entry(struct vhsakmt_context, ctx, &pending_contexts,
                        pending_destroy_link) {
      if (ctx->teardown_error && ctx->teardown_error != -EAGAIN)
         return true;
   }
   return false;
}

void
vhsakmt_retry_pending_contexts(void)
{
   static atomic_flag retry_active = ATOMIC_FLAG_INIT;
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   uint64_t now = vhsakmt_retry_clock();

   if (atomic_flag_test_and_set_explicit(&retry_active, memory_order_acquire))
      return;
   vhsakmt_worker_drain();
   list_for_each_entry_safe(struct vhsakmt_context, ctx, &pending_contexts,
                            pending_destroy_link) {
      int ret;

      if (ctx->teardown_retries >= 8 || now < ctx->retry_after_ns)
         continue;
      ret = vhsakmt_context_deinit(ctx);
      if (!ret)
         ret = vhsakmt_release_context(ctx);
      if (ret)
         vhsakmt_schedule_retry(ctx, ret);
   }
   pthread_mutex_lock(&b->hsakmt_mutex);
   b->quarantined = b->failed_objects || vhsakmt_has_failed_contexts();
   pthread_mutex_unlock(&b->hsakmt_mutex);
   atomic_flag_clear_explicit(&retry_active, memory_order_release);
}

#ifdef USE_HSAKMT_CTX_API
static int
vhsakmt_device_init_ctx_nodes(struct vhsakmt_context *ctx)
{
   HsaSystemProperties sys_props = {0};
   uint32_t i;
   int ret;

   ret = HSAKMT_CALL(hsaKmtAcquireSystemProperties)(HSAKMT_CTX_ARG(ctx) &sys_props);
   if (ret) {
      vhsa_err("ctx acquire system properties failed, ret %d\n", ret);
      return ret;
   }

   if (sys_props.NumNodes == 0) {
      vhsa_err("ctx: no nodes found\n");
      return -EINVAL;
   }

   ctx->vhsakmt_num_nodes = sys_props.NumNodes;
   ctx->vhsakmt_gpu_count = 0;
   ctx->vhsakmt_nodes = calloc(ctx->vhsakmt_num_nodes, sizeof(struct vhsakmt_node));
   if (!ctx->vhsakmt_nodes) {
      vhsa_err("failed to alloc context nodes\n");
      return -ENOMEM;
   }

   for (i = 0; i < ctx->vhsakmt_num_nodes; i++) {
      struct vhsakmt_node *node = &ctx->vhsakmt_nodes[i];

      ret =
         HSAKMT_CALL(hsaKmtGetNodeProperties)(HSAKMT_CTX_ARG(ctx) i, &node->node_props);
      if (ret) {
         vhsa_err("ctx get node %d properties failed, ret %d\n", i, ret);
         free(ctx->vhsakmt_nodes);
         ctx->vhsakmt_nodes = NULL;
         return ret;
      }

      if (node->node_props.KFDGpuID)
         ctx->vhsakmt_gpu_count++;

      node->doorbell_base_addr = NULL;
      node->scratch_base = NULL;
   }

   return 0;
}

static void
vhsakmt_device_free_ctx_nodes(struct vhsakmt_context *ctx)
{
   if (!ctx || !ctx->vhsakmt_nodes)
      return;

   free(ctx->vhsakmt_nodes);
   ctx->vhsakmt_nodes = NULL;
}
#endif

static void
vhsakmt_device_detach_resource(struct virgl_context *vctx,
                               struct virgl_resource *res)
{
   struct vhsakmt_context *ctx = to_vhsakmt_context(to_drm_context(vctx));
   struct vhsakmt_object *obj =
       vhsakmt_context_get_object_from_res_id(ctx, res->res_id);

   if (!obj)
      return;

   obj->res = NULL;
   obj->guest_removed = true;

   vhsakmt_context_free_object(&ctx->base, &obj->base);
}

static void
vhsakmt_device_destroy(struct virgl_context *vctx)
{
   struct vhsakmt_context *ctx = to_vhsakmt_context(to_drm_context(vctx));
   int ret;

   vhsakmt_retry_pending_contexts();
   vhsakmt_worker_drain();
   ret = vhsakmt_context_deinit(ctx);
   if (!ret)
      ret = vhsakmt_release_context(ctx);
   if (ret) {
      vhsakmt_schedule_retry(ctx, ret);
      if (ret != -EAGAIN)
         fprintf(stderr, "rocm: retaining context %u after failed teardown: %d\n",
                 vctx->ctx_id, ret);
      list_addtail(&ctx->pending_destroy_link, &pending_contexts);
      if (ret != -EAGAIN)
         vhsakmt_device_backend()->quarantined = true;
   }
}

static void
vhsakmt_device_attach_resource(struct virgl_context *vctx,
                               struct virgl_resource *res)
{
   struct vhsakmt_context *ctx = to_vhsakmt_context(to_drm_context(vctx));
   struct vhsakmt_object *obj;
   enum virgl_resource_fd_type fd_type;
   int fd = -1;

   if (!ctx || !res)
      return;

   obj = vhsakmt_context_get_object_from_res_id(ctx, res->res_id);
   if (obj) {
      if (obj->guest_removed) {
         vhsa_err("resource %u is awaiting teardown", res->res_id);
         return;
      }
      obj->res = res;
      return;
   }

   if (res->fd_type == VIRGL_RESOURCE_FD_INVALID && res->iov && res->iov_count) {
      vhsa_err("guest-backed resource %u requires a host revocation contract",
               res->res_id);
      return;
   }

   fd_type = res->fd_type;

   /* clgl interop */
   if (fd_type == VIRGL_RESOURCE_OPAQUE_HANDLE) {
      struct stat statbuf;

      if (res->fd == -1) {
         fd_type = virgl_resource_export_fd(res, &fd);
         if (fd_type == VIRGL_RESOURCE_FD_INVALID || fd == -1) {
            vhsa_err("failed to export fd for res_id %u", res->res_id);
            return;
         }
      } else {
         fd = fcntl(res->fd, F_DUPFD_CLOEXEC, 0);
      }
      if (fd < 0)
         return;
      if (fstat(fd, &statbuf) || statbuf.st_size <= 0) {
         close(fd);
         return;
      }

      obj = vhsakmt_context_object_create(res->mapped,
                                          VIRGL_RENDERER_BLOB_FLAG_USE_SHAREABLE,
                                          res->map_size, VHSAKMT_OBJ_DMA_BUF);
      if (!obj) {
         vhsa_err("failed to create dmabuf object for res_id %u", res->res_id);
         close(fd);
         return;
      }
      struct vhsakmt_usage charge = { .objects = 1, .memory_bytes = statbuf.st_size };
      if (!vhsakmt_object_charge(ctx, obj, &charge)) {
         close(fd);
         free(obj);
         return;
      }

      obj->exported = true;
      obj->fd = fd;
      obj->owner_ctx = ctx;
      obj->res = res;
      vhsakmt_context_object_set_res_id(ctx, obj, res->res_id);
      vhsa_dbg("attach resource res_id %u, fd %d", obj->base.res_id, obj->fd);
   }
}

static int
vhsakmt_device_get_blob(struct virgl_context *vctx, uint32_t res_id, uint64_t blob_id,
                        uint64_t blob_size, uint32_t blob_flags,
                        struct virgl_context_blob *blob)
{
   struct vhsakmt_context *ctx = to_vhsakmt_context(to_drm_context(vctx));
   struct vhsakmt_object *obj;

   vhsa_dbg("blob_id %" PRIu64 ", res_id %u, blob_size 0x%" PRIx64 ", blob_flags 0x%x",
            blob_id, res_id, blob_size, blob_flags);

   if ((blob_id >> 32) != 0) {
      vhsa_err("invalid blob_id %" PRIu64, blob_id);
      return -EINVAL;
   }

   if (blob_id == 0) {
      int ret = vhsakmt_context_get_shmem_blob(ctx, "vhsakmt-shmem",
                                               sizeof(*ctx->shmem), blob_size,
                                               blob_flags, blob);
      if (ret) {
         vhsa_err("failed to get shmem blob, ret %d", ret);
         return ret;
      }

      ctx->shmem = (struct vhsakmt_shmem *)ctx->base.shmem;
      return 0;
   }

   if (!vhsakmt_context_res_id_unused(ctx, res_id)) {
      vhsa_err("invalid res_id %u", res_id);
      return -EINVAL;
   }

   obj = vhsakmt_context_retrieve_object_from_blob_id(ctx, blob_id);

   if (!obj) {
      vhsa_err("no object with blob_id %" PRIu64, blob_id);
      return -ENOENT;
   }

   if (obj->exported || obj->va_exported) {
      vhsa_err("already exported blob_id %" PRIu64, blob_id);
      vhsakmt_context_object_set_blob_id(ctx, obj, blob_id);
      return -EINVAL;
   }

   if (blob_flags & (VIRGL_RENDERER_BLOB_FLAG_USE_SHAREABLE |
                     VIRGL_RENDERER_BLOB_FLAG_USE_CROSS_DEVICE)) {
      vhsakmt_context_object_set_blob_id(ctx, obj, blob_id);
      return -EINVAL;
   }

   if (blob_flags & VIRGL_RENDERER_BLOB_FLAG_USE_MAPPABLE) {
        if (obj->type == VHSAKMT_OBJ_QUEUE || obj->type == VHSAKMT_OBJ_EVENT ||
           obj->type == VHSAKMT_OBJ_SCRATCH_MAP_MEM ||
           /* A scratch reservation's bo is a GPU VA with no host mapping. */
           (obj->reservation_only && (uintptr_t)obj->bo == obj->va) ||
           !obj->bo || blob_size > obj->base.size) {
         vhsakmt_context_object_set_blob_id(ctx, obj, blob_id);
         return -EINVAL;
      }
   }

   vhsakmt_context_object_set_res_id(ctx, obj, res_id);
   obj->owner_ctx = ctx;
   obj->resource_refs++;
   obj->va_exported = true;

   blob->type = VIRGL_RESOURCE_VA_HANDLE;
   blob->u.va_handle = obj->bo;
   blob->map_info = obj->map_info;
   blob->va_owner = obj;
   blob->va_release = vhsakmt_object_release_resource;

   return 0;
}

static int
vhsakmt_ccmd_nop(UNUSED struct vhsakmt_base_context *bctx,
                 UNUSED struct vhsakmt_ccmd_req *hdr)
{
   return 0;
}

static const struct vhsakmt_ccmd ccmd_dispatch[] = {
#define HSAHANDLER(N, n)                                                       \
   [VHSAKMT_CCMD_##                                                            \
       N] = {#N, vhsakmt_ccmd_##n, sizeof(struct vhsakmt_ccmd_##n##_req)}
    HSAHANDLER(NOP, nop),     HSAHANDLER(QUERY_INFO, query_info),
    HSAHANDLER(EVENT, event), HSAHANDLER(MEMORY, memory),
    HSAHANDLER(QUEUE, queue), HSAHANDLER(GL_INTER, gl_inter)};

static int
vhsakmt_device_submit_fence(struct virgl_context *vctx, uint32_t flags,
                            uint32_t ring_idx, uint64_t fence_id)
{
   struct vhsakmt_context *ctx;

   (void)flags;

   if (!vctx)
      return -EINVAL;

   ctx = to_vhsakmt_context(to_drm_context(vctx));

   if (ring_idx == 0) {
      ctx->last_fence_id = fence_id;
      vctx->fence_retire(vctx, ring_idx, fence_id);
   }

   return 0;
}

static void
vhsakmt_context_retire_fences(struct virgl_context *vctx)
{
   struct vhsakmt_context *ctx;

   if (!vctx)
      return;

   ctx = to_vhsakmt_context(to_drm_context(vctx));
   vctx->fence_retire(vctx, 0, ctx->last_fence_id);
}

/*
 * Guest addresses are GPU virtual addresses in each context's execution VM.
 * They are never mapped or reserved in the host process.
 */
static int
vhsakmt_device_vm_init_internal(struct vhsakmt_backend *b, uint64_t base_addr)
{
   uint64_t reserve_size;
   int ret;

   if (!b)
      return -EINVAL;

   if (base_addr == 0) {
      fprintf(stderr, "hsakmt: invalid base address 0x%lx\n", base_addr);
      return -EINVAL;
   }

   reserve_size = b->vamgr_vm_kfd_size;
   if (!reserve_size || reserve_size % vhsakmt_page_size() ||
       base_addr >= (1ULL << 47) || reserve_size > (1ULL << 47) - base_addr)
      return -EINVAL;

   /* Nothing is reserved on the host, so the pool covers the range at once. */
   ret = vhsakmt_init_vamgr(&b->vamgr, base_addr, reserve_size);
   if (ret)
      return ret;

   b->vamgr_vm_base_addr = base_addr;
   b->vamgr_vm_base_addr_end = base_addr + b->vamgr_vm_kfd_size;
   b->vamgr_initialized = true;

   return 0;
}

/* Only checks the range arithmetic; the host address space is never probed. */
static bool
vhsakmt_device_test_va_range(uint64_t base_addr, uint64_t size)
{
   return base_addr >= VHSA_FIXED_VM_BASE_ADDR && base_addr < (1ULL << 47) &&
          size && size <= (1ULL << 47) - base_addr;
}

static uint64_t
vhsakmt_device_negotiate_vm_base(struct vhsakmt_backend *b, uint64_t guest_vm_start)
{
   uint64_t total_size;
   uint64_t test_addr;
   uint64_t alignment = VHSA_1G_SIZE;
   int i;

   total_size = b->vamgr_vm_kfd_size;

   if (guest_vm_start >= VHSA_FIXED_VM_BASE_ADDR &&
       guest_vm_start < (1ULL << 48)) {
      test_addr = ROUND_DOWN_TO(guest_vm_start, alignment);
      if (vhsakmt_device_test_va_range(test_addr, total_size))
         return test_addr;
   }

   test_addr = VHSA_FIXED_VM_BASE_ADDR;
   if (vhsakmt_device_test_va_range(test_addr, total_size))
      return test_addr;

   for (i = 0; i < 16; i++) {
      test_addr = VHSA_FIXED_VM_BASE_ADDR + (i * 256 * VHSA_1G_SIZE);
      if (test_addr + total_size >= (1ULL << 47))
         break;
      if (vhsakmt_device_test_va_range(test_addr, total_size))
         return test_addr;
   }

   return 0;
}

int
vhsakmt_device_vm_init_negotiated(struct vhsakmt_backend *b, uint64_t guest_vm_start)
{
   uint64_t negotiated_base;
   int ret;

   if (!b)
      return -EINVAL;

   pthread_mutex_lock(&b->hsakmt_mutex);

   if (b->vamgr_initialized) {
      pthread_mutex_unlock(&b->hsakmt_mutex);
      return 0;
   }

   negotiated_base = vhsakmt_device_negotiate_vm_base(b, guest_vm_start);
   if (negotiated_base == 0) {
      pthread_mutex_unlock(&b->hsakmt_mutex);
      return -ENOMEM;
   }

   ret = vhsakmt_device_vm_init_internal(b, negotiated_base);

   pthread_mutex_unlock(&b->hsakmt_mutex);
   return ret;
}

static int
vhsakmt_device_vm_init(struct vhsakmt_backend *b)
{
   uint64_t total_size;
   uint64_t test_addr;
   int ret;
   int i;

   if (!b)
      return -EINVAL;

   pthread_mutex_lock(&b->hsakmt_mutex);

   if (b->vamgr.vm_va_base_addr != 0) {
      pthread_mutex_unlock(&b->hsakmt_mutex);
      return 0;
   }

   if (b->vamgr_vm_base_addr == 0) {
      fprintf(stderr, "hsakmt: invalid fixed base address 0x%lx\n",
              b->vamgr_vm_base_addr);
      pthread_mutex_unlock(&b->hsakmt_mutex);
      return -EINVAL;
   }

   ret = vhsakmt_device_vm_init_internal(b, b->vamgr_vm_base_addr);
   if (ret == 0 || b->vamgr_vm_base_addr != VHSA_FIXED_VM_BASE_ADDR) {
      pthread_mutex_unlock(&b->hsakmt_mutex);
      return ret;
   }

   total_size = b->vamgr_vm_kfd_size;

   for (i = 0; i < 16; i++) {
      test_addr = VHSA_FIXED_VM_BASE_ADDR + (i * 256 * VHSA_1G_SIZE);
      if (test_addr + total_size >= (1ULL << 47))
         break;
      if (vhsakmt_device_test_va_range(test_addr, total_size)) {
         ret = vhsakmt_device_vm_init_internal(b, test_addr);
         if (ret == 0) {
            pthread_mutex_unlock(&b->hsakmt_mutex);
            return ret;
         }
      }
   }

   pthread_mutex_unlock(&b->hsakmt_mutex);
   return ret;
}

static int
vhsakmt_device_get_nodes_properties(struct vhsakmt_backend *b)
{
   struct vhsakmt_node *node;
   uint32_t i;
   int ret;

   if (!b)
      return -EINVAL;

   ret = hsaKmtAcquireSystemProperties(&b->sys_props);
   if (ret) {
      fprintf(stderr, "hsakmt: acquire system properties failed, ret %d\n", ret);
      return ret;
   }
   b->topology_acquired = true;

   if (b->sys_props.NumNodes == 0) {
      fprintf(stderr, "hsakmt: no nodes found\n");
      return -EINVAL;
   }

   b->vhsakmt_num_nodes = b->sys_props.NumNodes;
   b->vhsakmt_nodes = calloc(b->vhsakmt_num_nodes, sizeof(struct vhsakmt_node));
   if (!b->vhsakmt_nodes) {
      fprintf(stderr, "hsakmt: failed to alloc nodes\n");
      return -ENOMEM;
   }

   for (i = 0; i < b->vhsakmt_num_nodes; i++) {
      node = vhsakmt_device_get_node(b, i);
      if (!node) {
         fprintf(stderr, "hsakmt: get node %d failed\n", i);
         return -EINVAL;
      }
      ret = hsaKmtGetNodeProperties(i, &node->node_props);
      if (ret) {
         fprintf(stderr, "hsakmt: get node %d properties failed, ret %d\n", i, ret);
         return ret;
      }
      if (node->node_props.KFDGpuID)
         b->vhsakmt_gpu_count += 1;
   }

   return 0;
}

static int
vhsakmt_read_limit(const char *name, uint64_t maximum, uint64_t *value)
{
   const char *text = getenv(name);
   char *end;
   unsigned long long parsed;

   if (!text)
      return 0;
   errno = 0;
   parsed = strtoull(text, &end, 0);
   if (*text < '0' || *text > '9' || errno || *end || parsed > maximum) {
      fprintf(stderr, "rocm: invalid quota setting %s\n", name);
      return -EINVAL;
   }
   *value = parsed;
   return 0;
}

static int
vhsakmt_init_limits(struct vhsakmt_backend *b)
{
   struct vhsakmt_backend parsed = {
      .context_limit = b->context_limit,
      .limits = b->limits,
      .context_limits = b->context_limits,
   };

#define VHSA_LIMIT(name, member, maximum)                     \
   do {                                                       \
      uint64_t value = parsed.member;                         \
      int result = vhsakmt_read_limit(name, maximum, &value); \
      if (result)                                             \
         return result;                                       \
      parsed.member = value;                                  \
   } while (0)
   VHSA_LIMIT("VHSA_MAX_CONTEXTS", context_limit, 4096);
   VHSA_LIMIT("VHSA_MAX_OBJECTS", limits.objects, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_OBJECTS_PER_CONTEXT", context_limits.objects, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_QUEUES", limits.queues, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_QUEUES_PER_CONTEXT", context_limits.queues, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_SDMA_QUEUES", limits.sdma_queues, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_SDMA_QUEUES_PER_CONTEXT", context_limits.sdma_queues, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_MEMORY_BYTES", limits.memory_bytes, 1ULL << 48);
   VHSA_LIMIT("VHSA_MAX_MEMORY_BYTES_PER_CONTEXT", context_limits.memory_bytes,
              1ULL << 48);
   VHSA_LIMIT("VHSA_MAX_VA_BYTES", limits.va_bytes, 1ULL << 48);
   VHSA_LIMIT("VHSA_MAX_VA_BYTES_PER_CONTEXT", context_limits.va_bytes, 1ULL << 48);
   VHSA_LIMIT("VHSA_MAX_MAPPINGS", limits.mappings, UINT32_MAX);
   VHSA_LIMIT("VHSA_MAX_MAPPINGS_PER_CONTEXT", context_limits.mappings, UINT32_MAX);
#undef VHSA_LIMIT
   b->context_limit = parsed.context_limit;
   b->limits = parsed.limits;
   b->context_limits = parsed.context_limits;
   return 0;
}

static void
init_vars_from_env()
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   const char *env;

   env = getenv("VHSA_VAMGR_VM_TYPE");
   if (env) {
      if (strcmp(env, "fixed") == 0) {
         b->vamgr_vm_base_addr_type = VHSA_VAMGR_VM_TYPE_FIXED_BASE;
      } else if (strcmp(env, "negotiated") == 0) {
         b->vamgr_vm_base_addr_type = VHSA_VAMGR_VM_TYPE_NEGOTIATED;
      } else {
         fprintf(stderr, "hsakmt: invalid VHSA_VAMGR_VM_TYPE value %s\n", env);
      }
   }

   env = getenv("VHSA_VAMGR_VM_BASE_ADDR");
   if (env)
      b->vamgr_vm_base_addr = strtoull(env, NULL, 0);

   env = getenv("VHSA_VAMGR_VM_KFD_SIZE");
   if (env)
      b->vamgr_vm_kfd_size = strtoull(env, NULL, 0);

   env = getenv("VHSA_DUMP_VA");
   if (env)
      hsakmt_set_dump_va(&b->vamgr, atoi(env));
}

void
vhsakmt_device_dump_va_space(struct vhsakmt_backend *b,
                             UNUSED struct vhsakmt_context *ctx)
{
   vhsa_dbg("guest GPU VA range: [0x%016lx - 0x%016lx] - 0x%lx (%lu GB)",
            b->vamgr_vm_base_addr, b->vamgr_vm_base_addr_end,
            b->vamgr_vm_base_addr_end - b->vamgr_vm_base_addr,
            (b->vamgr_vm_base_addr_end - b->vamgr_vm_base_addr) / (1024 * 1024 * 1024));
}

static int
vhsakmt_device_cleanup(struct vhsakmt_backend *b)
{
   int ret;

   b->initialized = false;
   memset(&b->hsakmt_capset, 0, sizeof(b->hsakmt_capset));
   if (b->context_count)
      return -EBUSY;

   if (b->probe_ctx) {
      ret = hsaKmtCloseSecondaryKFDCtx(b->probe_ctx);
      if (ret)
         return ret;
      b->probe_ctx = NULL;
   }

   if (b->vamgr_initialized) {
      if (b->vamgr.mem_used_size)
         return -EBUSY;
      vhsakmt_destroy_vamgr(&b->vamgr);
      b->vamgr_initialized = false;
   }

   if (b->topology_acquired) {
      ret = hsaKmtReleaseSystemProperties();
      if (ret)
         return ret;
      b->topology_acquired = false;
   }

   free(b->vhsakmt_nodes);
   b->vhsakmt_nodes = NULL;
   b->vhsakmt_num_nodes = 0;
   b->vhsakmt_gpu_count = 0;
   memset(&b->sys_props, 0, sizeof(b->sys_props));

   if (b->kfd_opened) {
      ret = HSAKMT_CLOSE_KFD();
      if (ret)
         return ret;
      b->kfd_opened = false;
      b->primary_ctx = NULL;
   }
   return 0;
}

int
vhsakmt_device_init(void)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   HsaVersionInfo info = {0};
   HSAint32 xnack_mode = -1;
   int ret, cleanup_ret;

   if (!list_is_empty(&pending_contexts))
      return -EBUSY;
   if (b->initialized)
      return 0;
   ret = vhsakmt_device_cleanup(b);
   if (ret)
      return ret;
   ret = vhsakmt_init_limits(b);
   if (ret)
      return ret;

   ret = HSAKMT_OPEN_KFD(b);
   if (ret && ret != HSAKMT_STATUS_KERNEL_ALREADY_OPENED) {
      fprintf(stderr, "hsakmt: open KFD failed, ret %d\n", ret);
      return ret;
   }
   b->kfd_opened = true;
   if (!b->primary_ctx) {
      ret = -EOPNOTSUPP;
      goto fail;
   }

   ret = hsaKmtGetXNACKMode(&xnack_mode);
   if (ret || xnack_mode != 0) {
      fprintf(stderr, "rocm: native context requires XNACK disabled (mode %d, ret %d)\n",
              xnack_mode, ret);
      ret = -EOPNOTSUPP;
      goto fail;
   }

   ret = hsaKmtGetVersion(&info);
   if (ret || info.KernelInterfaceMajorVersion != 1) {
      fprintf(stderr, "rocm: unsupported or unavailable KFD interface (ret %d)\n", ret);
      ret = -EOPNOTSUPP;
      goto fail;
   }

   ret = hsaKmtOpenSecondaryKFDCtx(&b->probe_ctx);
   if (b->probe_ctx == b->primary_ctx) {
      b->probe_ctx = NULL;
      ret = -EOPNOTSUPP;
   }
   if (ret || !b->probe_ctx) {
      fprintf(stderr, "rocm: independent secondary KFD context unavailable (ret %d)\n",
              ret);
      ret = ret ? ret : -EOPNOTSUPP;
      goto fail;
   }
   ret = hsaKmtCloseSecondaryKFDCtx(b->probe_ctx);
   if (ret)
      goto fail;
   b->probe_ctx = NULL;

   ret = vhsakmt_device_get_nodes_properties(b);
   if (ret) {
      fprintf(stderr, "hsakmt: init nodes failed, ret %d\n", ret);
      goto fail;
   }
   if (!b->vhsakmt_gpu_count) {
      ret = -ENODEV;
      goto fail;
   }

   for (uint32_t index = 0; index < b->vhsakmt_num_nodes; index++) {
      HsaNodeProperties *props = &b->vhsakmt_nodes[index].node_props;

      if (props->KFDGpuID && props->NumCPUCores) {
         fprintf(stderr, "rocm: native context requires discrete GPU nodes (node %u)\n",
                 index);
         ret = -EOPNOTSUPP;
         goto fail;
      }
   }

   /* Guest addresses are GPU-only, so the range is not sized to host memory. */
   b->vamgr_vm_kfd_size = VHSA_VAMGR_VM_MAX_KFD_SIZE;
   init_vars_from_env();

   if (b->vamgr_vm_base_addr_type != VHSA_VAMGR_VM_TYPE_NEGOTIATED) {
      ret = vhsakmt_device_vm_init(b);
      if (ret) {
         fprintf(stderr, "hsakmt: init vamgr failed, ret %d\n", ret);
         goto fail;
      }
   }

   b->hsakmt_capset.version_major = info.KernelInterfaceMajorVersion;
   b->hsakmt_capset.version_minor = info.KernelInterfaceMinorVersion;
   b->hsakmt_capset.context_type = VIRTGPU_HSAKMT_CONTEXT_AMDGPU;
   b->initialized = true;
   return 0;

fail:
   cleanup_ret = vhsakmt_device_cleanup(b);
   if (cleanup_ret)
      fprintf(stderr,
              "rocm: retaining partially initialized backend after cleanup failure: %d\n",
              cleanup_ret);
   return ret;
}

void
vhsakmt_device_fini(void)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   int ret;

   vhsakmt_retry_pending_contexts();
   if (!list_is_empty(&pending_contexts)) {
      fprintf(stderr, "rocm: retaining backend while context teardown is pending\n");
      return;
   }

   ret = vhsakmt_device_cleanup(b);
   if (ret)
      fprintf(stderr, "rocm: retaining backend after cleanup failure: %d\n", ret);
}

void
vhsakmt_device_reset(void)
{
   list_for_each_entry(struct vhsakmt_context, ctx, &pending_contexts,
                        pending_destroy_link) {
      ctx->teardown_retries = 0;
      ctx->retry_after_ns = 0;
      if (!ctx->deinitialized) {
         struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};

         for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
            hash_table_foreach(tables[index], entry) {
               struct vhsakmt_object *obj = entry->data;

               obj->cleanup_retries = 0;
               obj->cleanup_retry_after_ns = 0;
            }
         }
      }
   }
   vhsakmt_retry_pending_contexts();
}

size_t
vhsakmt_device_get_capset(UNUSED uint32_t set, UNUSED void *caps)
{
   struct virgl_renderer_capset_hsakmt *c = caps;
   struct vhsakmt_backend *b = vhsakmt_device_backend();

   if (c)
      *c = b->hsakmt_capset;

   return sizeof(*c);
}

static enum virgl_resource_fd_type
vhsakmt_device_export(struct virgl_context *vctx,
                      struct virgl_resource *res, int *out_fd)
{
   struct vhsakmt_context *ctx = to_vhsakmt_context(to_drm_context(vctx));
   struct vhsakmt_object *obj = vhsakmt_context_get_object_from_res_id(ctx, res->res_id);
   int ret;

   if (!obj) {
      vhsa_err("no object with resid %d", res->res_id);
      return VIRGL_RESOURCE_FD_INVALID;
   }

   vhsa_dbg("exporting obj=%p, res_id=%u", (void *)obj, res->res_id);

   if (obj->exported && obj->fd != -1) {
      *out_fd = obj->fd;
      return VIRGL_RESOURCE_FD_DMABUF;
   }

   if (!obj->exec_owned) {
      vhsa_err("object res_id %u has no exportable execution BO", res->res_id);
      return VIRGL_RESOURCE_FD_INVALID;
   }
   ret = vhsakmt_kfd_bo_export(ctx, &obj->exec_bo, out_fd);
   if (ret) {
      vhsa_err("failed to export dmabuf fd: %d", ret);
      return VIRGL_RESOURCE_FD_INVALID;
   }

   vhsa_dbg("exported dmabuf fd %d for res_id %u", *out_fd, res->res_id);

   return VIRGL_RESOURCE_FD_DMABUF;
}

struct virgl_context *
vhsakmt_device_create(UNUSED size_t debug_len, UNUSED const char *debug_name)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   struct vhsakmt_context *ctx;
   const char *debug_env;

   if (!vhsakmt_device_backend()->initialized)
      return NULL;
   vhsakmt_retry_pending_contexts();
   if (b->quarantined)
      return NULL;

   pthread_mutex_lock(&b->hsakmt_mutex);
   if (b->context_count >= b->context_limit) {
      pthread_mutex_unlock(&b->hsakmt_mutex);
      fprintf(stderr, "rocm: context quota exhausted (%u)\n", b->context_limit);
      return NULL;
   }
   b->context_count++;
   pthread_mutex_unlock(&b->hsakmt_mutex);

   ctx = calloc(1, sizeof(struct vhsakmt_context));
   if (!ctx)
      goto fail_quota;
   ctx->context_accounted = true;

   ctx->debug_name = strndup(debug_name ? debug_name : "", MIN2(debug_len, 255));
   if (!ctx->debug_name)
      goto fail_name;
   debug_env = getenv("VHSA_DEBUG");
   if (debug_env)
      ctx->debug = atoi(debug_env);

   if (!vhsakmt_context_init(ctx, -1, ccmd_dispatch,
                             ARRAY_SIZE(ccmd_dispatch)))
      goto fail_name;

#ifdef USE_HSAKMT_CTX_API
   /* Only the allocator is shared; guest queues use the independent exec VM. */
   ctx->kfd_ctx = b->primary_ctx;
   int ret = vhsakmt_device_init_ctx_nodes(ctx);
   if (ret) {
      fprintf(stderr, "hsakmt: initialize kfd context nodes failed, ret %d\n", ret);
      goto fail_context;
   }
   ret = vhsakmt_kfd_open(ctx);
   if (ret) {
      fprintf(stderr, "rocm: create execution context failed, ret %d\n", ret);
      goto fail_context;
   }
#endif

   ctx->base.base.destroy = vhsakmt_device_destroy;
   ctx->base.base.attach_resource = vhsakmt_device_attach_resource;
   ctx->base.base.get_blob = vhsakmt_device_get_blob;
   ctx->base.base.submit_fence = vhsakmt_device_submit_fence;
   ctx->base.base.detach_resource = vhsakmt_device_detach_resource;
   ctx->base.base.retire_fences = vhsakmt_context_retire_fences;
   ctx->base.free_object = vhsakmt_context_free_object;
   ctx->base.base.export_opaque_handle = vhsakmt_device_export;
   ctx->base.base.supports_readonly = true;

   vhsakmt_device_dump_va_space(vhsakmt_device_backend(), ctx);

   return &ctx->base.base;

#ifdef USE_HSAKMT_CTX_API
fail_context:
   ret = vhsakmt_context_deinit(ctx);
   if (!ret)
      ret = vhsakmt_release_context(ctx);
   if (ret) {
      vhsakmt_schedule_retry(ctx, ret);
      list_addtail(&ctx->pending_destroy_link, &pending_contexts);
      if (ret != -EAGAIN)
         b->quarantined = true;
   }
   return NULL;
#endif
fail_name:
   free((void *)ctx->debug_name);
   free(ctx);
fail_quota:
   pthread_mutex_lock(&b->hsakmt_mutex);
   assert(b->context_count);
   b->context_count--;
   pthread_mutex_unlock(&b->hsakmt_mutex);
   return NULL;
}
