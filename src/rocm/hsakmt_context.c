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

#include "hsakmt_context.h"
#include "hsakmt_query.h"
#include "hsakmt_events.h"
#include "hsakmt_memory.h"
#include "hsakmt_queues.h"
#include "util/hsakmt_util.h"
#include "vhsakmt_worker.h"

#ifndef VHSAKMT_ASYNC_FREE
#define VHSAKMT_ASYNC_FREE 1
#endif

static struct vhsakmt_backend backend = {
    .context_type = VIRTGPU_HSAKMT_CONTEXT_AMDGPU,
    .name = "amdgpu-hsakmt",
    .vamgr_vm_base_addr_type = VHSA_VAMGR_VM_TYPE_FIXED_BASE,
    .vamgr_vm_base_addr = VHSA_FIXED_VM_BASE_ADDR,
    .vamgr_vm_kfd_size = 0,
    .vhsakmt_open_count = 0,
    .hsakmt_mutex = PTHREAD_MUTEX_INITIALIZER,
    .vhsakmt_num_nodes = 0,
    .vhsakmt_nodes = NULL,
    .vamgr_initialized = false,
   .context_limit = 64,
    .limits = {
       .memory_bytes = 64ULL << 30,
       .va_bytes = 8ULL << 40,
       .objects = 131072,
       .queues = 1024,
       .sdma_queues = 8,
       .mappings = 65536,
    },
    .context_limits = {
       .memory_bytes = 32ULL << 30,
       .va_bytes = 1ULL << 40,
       .objects = 32768,
       .queues = 128,
       .sdma_queues = 4,
       .mappings = 16384,
    },
};

/* Object type name strings for debugging */
static const char * const obj_type_names[] = {
   "VHSAKMT_OBJ_HOST_MEM",
   "VHSAKMT_OBJ_USERPTR",
   "VHSAKMT_OBJ_EVENT",
   "VHSAKMT_OBJ_QUEUE",
   "VHSAKMT_OBJ_DOORBELL_PTR",
   "VHSAKMT_OBJ_DOORBELL_RW_PTR",
   "VHSAKMT_OBJ_QUEUE_MEM",
   "VHSAKMT_OBJ_DMA_BUF",
   "VHSAKMT_OBJ_SCRATCH_MAP_MEM",
};

struct vhsakmt_backend *
vhsakmt_device_backend(void)
{
   return &backend;
}

#ifdef USE_HSAKMT_CTX_API
struct vhsakmt_node *
vhsakmt_device_ctx_get_node(struct vhsakmt_context *ctx, uint32_t node_id)
{
   if (!ctx || !ctx->vhsakmt_num_nodes || node_id >= ctx->vhsakmt_num_nodes)
      return NULL;

   return &ctx->vhsakmt_nodes[node_id];
}
#endif

struct vhsakmt_node *
vhsakmt_device_get_node(struct vhsakmt_backend *b, uint32_t node_id)
{
   if (!b || !b->vhsakmt_num_nodes || node_id >= b->vhsakmt_num_nodes)
      return NULL;

   return &b->vhsakmt_nodes[node_id];
}

const char *
vhsakmt_object_type_name(vhsakmt_object_type_t type)
{
   if (type >= 0 && type < VHSAKMT_OBJ_TYPE_MAX)
      return obj_type_names[type];

   return "VHSAKMT_OBJ_INVALID";
}

bool
vhsakmt_context_init(struct vhsakmt_context *ctx, int fd,
                     const struct vhsakmt_ccmd *ccmd_dispatch,
                     unsigned int dispatch_size)
{
   if (!ctx)
      return false;

   list_inithead(&ctx->pending_destroy_link);
   list_inithead(&ctx->scratch_allocations);
   ctx->exec_fd = -1;

   return drm_context_init(&ctx->base, fd, ccmd_dispatch, dispatch_size);
}

static int
vhsakmt_context_stop_queues(struct vhsakmt_context *ctx, struct hash_table *table)
{
   hash_table_foreach(table, entry) {
      struct vhsakmt_object *obj = entry->data;
      int ret;

      if (obj->type != VHSAKMT_OBJ_QUEUE)
         continue;
      ret = vhsakmt_object_cleanup_ready(obj);
      if (ret)
         return ret;
      ret = vhsakmt_destroy_native_queue(ctx, obj->queue);
      if (ret) {
         vhsakmt_object_cleanup_failed(obj);
         return ret;
      }
   }
   return 0;
}

int
vhsakmt_context_deinit(struct vhsakmt_context *ctx)
{
   int ret;
   unsigned remaining;

   if (!ctx)
      return -EINVAL;
   if (ctx->deinitialized)
      return 0;

   ctx->destroying = true;
   ctx->teardown_error = 0;
   struct hash_table *tables[] = {ctx->base.blob_table, ctx->base.resource_table};

   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      hash_table_foreach(tables[index], entry) {
         struct vhsakmt_object *obj = entry->data;

         obj->res = NULL;
         if (obj->type == VHSAKMT_OBJ_QUEUE_MEM)
            obj->guest_removed = true;
      }
   }

   for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
      ret = vhsakmt_context_stop_queues(ctx, tables[index]);
      if (ret) {
         ctx->teardown_error = ret;
         return ret;
      }
   }

   ret = vhsakmt_clear_trap_handlers(ctx);
   if (ret) {
      ctx->teardown_error = ret;
      return ret;
   }

   do {
      remaining = tables[0]->entries + tables[1]->entries;
      for (unsigned index = 0; index < ARRAY_SIZE(tables); index++) {
         hash_table_foreach(tables[index], entry) {
            struct vhsakmt_object *obj = entry->data;

            vhsakmt_context_free_object(&ctx->base, &obj->base);
         }
      }
   } while (tables[0]->entries + tables[1]->entries < remaining);

   if (tables[0]->entries || tables[1]->entries)
      return ctx->teardown_error ? ctx->teardown_error : -EAGAIN;

   drm_context_deinit(&ctx->base);
   assert(list_is_empty(&ctx->scratch_allocations));
   free(ctx->drm_devices);
   ctx->drm_devices = NULL;
   ctx->drm_device_count = 0;
   ctx->deinitialized = true;
   return 0;
}

void
vhsakmt_context_fence_retire(struct virgl_context *vctx, uint32_t ring_idx,
                              uint64_t fence_id)
{
   if (!vctx)
      return;

   drm_context_fence_retire(vctx, ring_idx, fence_id);
}

void *
vhsakmt_context_rsp(struct vhsakmt_context *ctx,
                    const struct vdrm_ccmd_req *hdr, size_t len)
{
   if (!ctx || !hdr)
      return NULL;

   return drm_context_rsp(&ctx->base, hdr, len);
}

int
vhsakmt_context_get_shmem_blob(struct vhsakmt_context *ctx,
                               const char *name, size_t shmem_size,
                               uint64_t blob_size, uint32_t blob_flags,
                               struct virgl_context_blob *blob)
{
   if (!ctx || !name || !blob)
      return -EINVAL;

   return drm_context_get_shmem_blob(&ctx->base, name, shmem_size, blob_size,
                                     blob_flags, blob);
}

bool
vhsakmt_context_blob_id_valid(struct vhsakmt_context *ctx, uint32_t blob_id)
{
   if (!ctx)
      return false;

   return drm_context_blob_id_valid(&ctx->base, blob_id);
}

struct vhsakmt_object *
vhsakmt_context_retrieve_object_from_blob_id(struct vhsakmt_context *ctx,
                                             uint64_t blob_id)
{
   struct drm_object *obj;

   if (!ctx)
      return NULL;

   obj = drm_context_retrieve_object_from_blob_id(&ctx->base, blob_id);
   if (!obj)
      return NULL;

   return to_vhsakmt_object(obj);
}

void
vhsakmt_context_object_set_blob_id(struct vhsakmt_context *ctx,
                                   struct vhsakmt_object *obj,
                                   uint32_t blob_id)
{
   if (!ctx || !obj)
      return;

   drm_context_object_set_blob_id(&ctx->base, &obj->base, blob_id);
}

void
vhsakmt_context_object_set_res_id(struct vhsakmt_context *ctx,
                                  struct vhsakmt_object *obj,
                                  uint32_t res_id)
{
   if (!ctx || !obj)
      return;

   drm_context_object_set_res_id(&ctx->base, &obj->base, res_id);
}

struct vhsakmt_object *
vhsakmt_context_get_object_from_res_id(struct vhsakmt_context *ctx,
                                       uint32_t res_id)
{
   struct drm_object *obj;

   if (!ctx)
      return NULL;

   obj = drm_context_get_object_from_res_id(&ctx->base, res_id);
   if (!obj)
      return NULL;

   return to_vhsakmt_object(obj);
}

bool
vhsakmt_context_res_id_unused(struct vhsakmt_context *ctx, uint32_t res_id)
{
   if (!ctx)
      return true;

   return drm_context_res_id_unused(&ctx->base, res_id);
}

static bool
vhsakmt_usage_fits(const struct vhsakmt_usage *used,
                   const struct vhsakmt_usage *limit,
                   const struct vhsakmt_usage *charge)
{
#define VHSA_FITS(field) \
   (used->field <= limit->field && charge->field <= limit->field - used->field)
   return VHSA_FITS(memory_bytes) && VHSA_FITS(va_bytes) && VHSA_FITS(objects) &&
          VHSA_FITS(queues) && VHSA_FITS(sdma_queues) && VHSA_FITS(mappings);
#undef VHSA_FITS
}

bool
vhsakmt_quota_reserve(struct vhsakmt_context *ctx, const struct vhsakmt_usage *charge)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   bool allowed;

   vhsakmt_retry_pending_contexts();
   pthread_mutex_lock(&b->hsakmt_mutex);
   allowed = !ctx->destroying && !ctx->deinitialized && !b->quarantined &&
      vhsakmt_usage_fits(&ctx->usage, &b->context_limits, charge) &&
      vhsakmt_usage_fits(&b->usage, &b->limits, charge);
   if (allowed) {
#define VHSA_ADD(field)                  \
   do {                                  \
      ctx->usage.field += charge->field; \
      b->usage.field += charge->field;   \
   } while (0)
      VHSA_ADD(memory_bytes);
      VHSA_ADD(va_bytes);
      VHSA_ADD(objects);
      VHSA_ADD(queues);
      VHSA_ADD(sdma_queues);
      VHSA_ADD(mappings);
#undef VHSA_ADD
   }
   pthread_mutex_unlock(&b->hsakmt_mutex);
   return allowed;
}

void
vhsakmt_quota_release(struct vhsakmt_context *ctx, const struct vhsakmt_usage *charge)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();

   pthread_mutex_lock(&b->hsakmt_mutex);
#define VHSA_SUB(field)                                                             \
   do {                                                                             \
      assert(ctx->usage.field >= charge->field && b->usage.field >= charge->field); \
      ctx->usage.field -= charge->field;                                            \
      b->usage.field -= charge->field;                                              \
   } while (0)
   VHSA_SUB(memory_bytes);
   VHSA_SUB(va_bytes);
   VHSA_SUB(objects);
   VHSA_SUB(queues);
   VHSA_SUB(sdma_queues);
   VHSA_SUB(mappings);
#undef VHSA_SUB
   pthread_mutex_unlock(&b->hsakmt_mutex);
}

bool
vhsakmt_object_charge(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                      const struct vhsakmt_usage *charge)
{
   if (obj->accounted || !vhsakmt_quota_reserve(ctx, charge))
      return false;
   obj->owner_ctx = ctx;
   obj->charge = *charge;
   obj->accounted = true;
   return true;
}

void
vhsakmt_object_uncharge(struct vhsakmt_object *obj)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();

   if (!obj->accounted)
      return;
   if (obj->cleanup_failed) {
      pthread_mutex_lock(&b->hsakmt_mutex);
      assert(b->failed_objects);
      b->failed_objects--;
      obj->cleanup_failed = false;
      pthread_mutex_unlock(&b->hsakmt_mutex);
   }
   if (obj->charge.sdma_queues) {
      pthread_mutex_lock(&b->hsakmt_mutex);
      assert(obj->sdma_node < b->vhsakmt_num_nodes &&
             b->vhsakmt_nodes[obj->sdma_node].sdma_queues);
      b->vhsakmt_nodes[obj->sdma_node].sdma_queues--;
      pthread_mutex_unlock(&b->hsakmt_mutex);
   }
   vhsakmt_quota_release(obj->owner_ctx, &obj->charge);
   memset(&obj->charge, 0, sizeof(obj->charge));
   obj->accounted = false;
}

void
vhsakmt_object_cleanup_failed(struct vhsakmt_object *obj)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();

   if (!obj->accounted)
      return;
   pthread_mutex_lock(&b->hsakmt_mutex);
   if (!obj->cleanup_failed) {
      b->failed_objects++;
      obj->cleanup_failed = true;
   }
   if (obj->cleanup_retries < 8)
      obj->cleanup_retries++;
   obj->cleanup_retry_after_ns = vhsakmt_retry_clock() +
      (100000000ULL << MIN2(obj->cleanup_retries, 5));
   b->quarantined = true;
   pthread_mutex_unlock(&b->hsakmt_mutex);
}

int
vhsakmt_object_cleanup_ready(struct vhsakmt_object *obj)
{
   if (obj->cleanup_blocked)
      return -EOWNERDEAD;
   if (!obj->cleanup_failed)
      return 0;
   if (obj->cleanup_retries >= 8)
      return -EBUSY;
   if (vhsakmt_retry_clock() < obj->cleanup_retry_after_ns)
      return -EAGAIN;
   return 0;
}

bool
vhsakmt_queue_charge(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                     uint32_t node_id, bool sdma)
{
   struct vhsakmt_backend *b = vhsakmt_device_backend();
   struct vhsakmt_usage charge = { .objects = 1, .queues = 1, .sdma_queues = sdma };

   if (sdma) {
      pthread_mutex_lock(&b->hsakmt_mutex);
      struct vhsakmt_node *node = vhsakmt_device_get_node(b, node_id);
      uint64_t capacity = node ? ((uint64_t)node->node_props.NumSdmaEngines +
                                  node->node_props.NumSdmaXgmiEngines) *
                                    node->node_props.NumSdmaQueuesPerEngine
                               : 0;
      if (!node || !capacity || node->sdma_queues >= capacity) {
         pthread_mutex_unlock(&b->hsakmt_mutex);
         return false;
      }
      node->sdma_queues++;
      pthread_mutex_unlock(&b->hsakmt_mutex);
   }
   if (!vhsakmt_object_charge(ctx, obj, &charge)) {
      if (sdma) {
         pthread_mutex_lock(&b->hsakmt_mutex);
         b->vhsakmt_nodes[node_id].sdma_queues--;
         pthread_mutex_unlock(&b->hsakmt_mutex);
      }
      return false;
   }
   obj->sdma_node = node_id;
   return true;
}

struct vhsakmt_object *
vhsakmt_context_object_create(HSAKMT_BO_HANDLE handle,
                               uint32_t flags,
                               uint64_t size,
                               vhsakmt_object_type_t type)
{
   struct vhsakmt_object *obj;

   obj = calloc(1, sizeof(*obj));
   if (!obj)
      return NULL;

   obj->bo = handle;
   obj->fd = -1;
   obj->flags = flags;
   obj->base.size = size;
   obj->type = type;
   obj->map_info = type == VHSAKMT_OBJ_DOORBELL_PTR ?
      VIRGL_RENDERER_MAP_CACHE_UNCACHED : VIRGL_RENDERER_MAP_CACHE_CACHED;
   list_inithead(&obj->scratch_alloc_link);
   list_inithead(&obj->scratch_map_link);
   list_inithead(&obj->scratch_maps);
   list_inithead(&obj->va_op_mappings);

   return obj;
}

static void
vhsakmt_context_remove_object(struct vhsakmt_context *ctx,
                               struct vhsakmt_object *obj)
{
   struct hash_entry *entry;

   if (!ctx || !obj)
      return;

   entry = hash_table_search(ctx->base.resource_table, obj->base.res_id);
   if (entry && entry->data == obj)
      _mesa_hash_table_remove(ctx->base.resource_table, entry);

   entry = hash_table_search(ctx->base.blob_table, obj->base.blob_id);
   if (entry && entry->data == obj)
      _mesa_hash_table_remove(ctx->base.blob_table, entry);
}

static inline bool
vhsakmt_object_is_async_free(const struct vhsakmt_object *obj)
{
   if (obj->owner_ctx || obj->userptr_registered || obj->registration_releasing)
      return false;

#if VHSAKMT_ASYNC_FREE
   switch (obj->type) {
   case VHSAKMT_OBJ_HOST_MEM:
      return !((const HsaMemFlags *)&obj->flags)->ui32.Scratch;
   case VHSAKMT_OBJ_USERPTR:
      return !obj->userptr_alias;
   default:
      return false;
   }
#else
   (void)obj;
   return false;
#endif
}

struct vhsakmt_free_job {
   struct vhsakmt_context *ctx;
   struct vhsakmt_object *obj;
};

static void
vhsakmt_object_free_detached(struct vhsakmt_context *ctx,
                             struct vhsakmt_object *obj)
{
   switch (obj->type) {
   case VHSAKMT_OBJ_HOST_MEM:
      vhsakmt_free_host_mem(ctx, obj);
      break;
   case VHSAKMT_OBJ_USERPTR:
      vhsakmt_free_userptr(ctx, obj);
      break;
   default:
      break;
   }
   free(obj);
}

static void
vhsakmt_free_job_run(void *arg)
{
   struct vhsakmt_free_job *job = arg;

   vhsakmt_object_free_detached(job->ctx, job->obj);
   free(job);
}

static bool
vhsakmt_defer_object_free(struct vhsakmt_context *ctx,
                          struct vhsakmt_object *obj)
{
   struct vhsakmt_free_job *job = malloc(sizeof(*job));

   if (!job)
      return false;
   job->ctx = ctx;
   job->obj = obj;

   if (!vhsakmt_worker_enqueue(vhsakmt_free_job_run, job)) {
      free(job);
      return false;
   }
   return true;
}

void
vhsakmt_object_release_resource(void *owner)
{
   struct vhsakmt_object *obj = owner;
   struct vhsakmt_context *ctx = obj->owner_ctx;

   assert(obj->resource_refs);
   obj->resource_refs--;
   if (!obj->resource_refs) {
      obj->res = NULL;
      obj->guest_removed = true;
      vhsakmt_context_free_object(&ctx->base, &obj->base);
   }
   if (ctx->destroying) {
      if (ctx->teardown_error == -EAGAIN)
         ctx->retry_after_ns = 0;
      vhsakmt_retry_pending_contexts();
   }
}

void
vhsakmt_context_free_object(struct vhsakmt_base_context *bctx,
                             struct vhsakmt_base_object *bobj)
{
   struct vhsakmt_context *ctx;
   struct vhsakmt_object *obj;
   int ret = 0;

   if (!bctx || !bobj)
      return;

   ctx = to_vhsakmt_context(bctx);
   obj = to_vhsakmt_object(bobj);

   if (obj->resource_refs || obj->trap_bound)
      return;
   ret = vhsakmt_object_cleanup_ready(obj);
   if (ret) {
      if (ret != -EAGAIN)
         ctx->teardown_error = ret;
      return;
   }

   if (vhsakmt_object_is_async_free(obj)) {
      vhsakmt_context_remove_object(ctx, obj);
      if (!vhsakmt_defer_object_free(ctx, obj))
         vhsakmt_object_free_detached(ctx, obj);
      return;
   }

   switch (obj->type) {
   case VHSAKMT_OBJ_USERPTR:
      ret = vhsakmt_free_userptr(ctx, obj);
      break;

   case VHSAKMT_OBJ_HOST_MEM:
      ret = vhsakmt_free_host_mem(ctx, obj);
      break;

   case VHSAKMT_OBJ_QUEUE_MEM:
      ret = vhsakmt_free_host_mem(ctx, obj);
      break;

   case VHSAKMT_OBJ_DOORBELL_RW_PTR:
      if (obj->owns_mapping) {
         if (munmap(obj->bo, obj->base.size))
            ret = -errno;
         else {
            close(obj->fd);
            obj->fd = -1;
            obj->bo = NULL;
         }
      }
      break;
   case VHSAKMT_OBJ_DOORBELL_PTR:
      break;

   case VHSAKMT_OBJ_EVENT:
      ret = vhsakmt_free_event_obj(ctx, obj);
      break;

   case VHSAKMT_OBJ_QUEUE:
      ret = vhsakmt_free_queue_obj(ctx, obj);
      if (ret) {
         vhsa_err("failed to destroy queue resource %u, ret %d",
                  obj->base.res_id, ret);
         ctx->teardown_error = ret;
         vhsakmt_object_cleanup_failed(obj);
         return;
      }
      break;

   case VHSAKMT_OBJ_SCRATCH_MAP_MEM:
      ret = vhsakmt_free_scratch_map_mem(ctx, obj);
      break;

   case VHSAKMT_OBJ_DMA_BUF:
      ret = vhsakmt_free_dmabuf_obj(ctx, obj);
      break;

   default:
      vhsa_err("unknown object type %d", obj->type);
      break;
   }

   if (ret == -EAGAIN)
      return;
   if (ret == -EBUSY) {
      if (obj->type != VHSAKMT_OBJ_QUEUE_MEM || !obj->queue_obj) {
         ctx->teardown_error = ret;
         vhsakmt_object_cleanup_failed(obj);
      }
      vhsa_dbg("object type %s busy, res_id %u skipped",
               vhsakmt_object_type_name(obj->type), obj->base.res_id);
      return;
   }
   if (ret) {
      vhsa_err("failed to free object type %s, res_id %u, ret %d",
               vhsakmt_object_type_name(obj->type), obj->base.res_id, ret);
      if (obj->owner_ctx || obj->userptr_registered || obj->registration_releasing) {
         ctx->teardown_error = ret;
         vhsakmt_object_cleanup_failed(obj);
         return;
      }
   }

   vhsakmt_context_remove_object(ctx, obj);
   vhsakmt_object_uncharge(obj);
   free(obj);
}
