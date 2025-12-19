/*
 * Copyright 2025 Advanced Micro Devices, Inc
 * SPDX-License-Identifier: MIT
 */

#ifndef HSAKMT_CONTEXT_H_
#define HSAKMT_CONTEXT_H_

#include "libdrm/amdgpu.h"

#include "drm_context.h"
#include "hsakmt_device.h"
#include "hsakmt_virtio_proto.h"
#include "hsakmt_vm.h"
#include "util/list.h"

#ifdef ENABLE_ROCM

#define HSAKMT_BO_HANDLE void *

/* reuse the drm context and obj but use hsakmt_base for further upgrade */
#define vhsakmt_base_context drm_context
#define vhsakmt_base_object drm_object
#define vhsakmt_ccmd drm_ccmd

/* A BO allocated by the guest context's own execution KFD process. */
struct vhsakmt_kfd_bo {
   uint64_t handle;
   uint64_t va;
   uint64_t size;
   void *cpu;
   uint32_t node_id;
   uint64_t mapped_nodes;
   bool charged;
};

struct vhsakmt_node {
   HsaNodeProperties node_props;
   amdgpu_device_handle exec_device;
   /* Remapped to wait for and flush GEM VA page-table updates. */
   struct vhsakmt_kfd_bo tlb_sync;
   /* Set until a barrier after a GEM VA change has succeeded. */
   bool vm_sync_pending;
   void *doorbell_base_addr;
   void *scratch_base;
   uint32_t sdma_queues;
   bool trap_active;
};

struct vhsakmt_usage {
   uint64_t memory_bytes;
   uint64_t va_bytes;
   uint32_t objects;
   uint32_t queues;
   uint32_t sdma_queues;
   uint32_t mappings;
};

struct vhsakmt_backend {
   uint32_t context_type;
   const char *name;
   struct virgl_renderer_capset_hsakmt hsakmt_capset;

#ifdef USE_HSAKMT_CTX_API
   HsaKFDContext *primary_ctx; /* Primary KFD context for backend operations */
   HsaKFDContext *probe_ctx;
#endif

   hsakmt_vamgr_t vamgr;

   uint32_t vamgr_vm_base_addr_type;
   uint64_t vamgr_vm_base_addr; /* for VHSA_VAMGR_VM_FIXED_BASE */
   uint64_t vamgr_vm_kfd_size; /* memory alloc from kfd total reserve size */
   uint64_t vamgr_vm_base_addr_end;

   uint32_t vhsakmt_open_count;
   uint32_t runtime_users;
   bool runtime_setup_ttmp;
   HSAKMT_STATUS runtime_error;
   HsaSystemProperties sys_props;
   pthread_mutex_t hsakmt_mutex;
   uint32_t vhsakmt_num_nodes;
   uint32_t vhsakmt_gpu_count;
   struct vhsakmt_node *vhsakmt_nodes;
   bool vamgr_initialized;
   bool kfd_opened;
   bool topology_acquired;
   bool initialized;
   uint32_t context_limit;
   uint32_t context_count;
   struct vhsakmt_usage limits;
   struct vhsakmt_usage context_limits;
   struct vhsakmt_usage usage;
   bool quarantined;
   uint32_t failed_objects;
};

struct vhsakmt_context {
   struct vhsakmt_base_context base;

   struct vhsakmt_shmem *shmem;
   int exec_fd;

   const char *debug_name;
   uint32_t pid;

   amdgpu_device_handle dev;
   int debug;

   amdgpu_device_handle *drm_devices;
   uint32_t drm_device_count;

   struct hash_table_u64 *id_to_ctx;

   struct list_head pending_destroy_link;
   struct list_head scratch_allocations;
   struct vhsakmt_kfd_bo *event_page;
   bool event_page_registered;
   bool destroying;
   bool deinitialized;
   bool context_accounted;
   struct vhsakmt_usage usage;
   int teardown_error;
   uint32_t teardown_retries;
   uint64_t retry_after_ns;
   uint64_t scratch_base;
   bool runtime_enabled;
   bool runtime_setup_ttmp;

#ifdef USE_HSAKMT_CTX_API
   HsaKFDContext *kfd_ctx; /* Borrowed backend allocator; no guest execution */
   uint32_t vhsakmt_num_nodes;
   uint32_t vhsakmt_gpu_count;
   struct vhsakmt_node *vhsakmt_nodes;
#endif

   uint64_t last_fence_id;
};
DEFINE_CAST(vhsakmt_base_context, vhsakmt_context)

typedef enum vhsakmt_object_type {
   VHSAKMT_OBJ_HOST_MEM,
   VHSAKMT_OBJ_USERPTR,
   VHSAKMT_OBJ_EVENT,
   VHSAKMT_OBJ_QUEUE,
   VHSAKMT_OBJ_DOORBELL_PTR,
   VHSAKMT_OBJ_DOORBELL_RW_PTR,
   VHSAKMT_OBJ_QUEUE_MEM,
   VHSAKMT_OBJ_DMA_BUF,
   VHSAKMT_OBJ_SCRATCH_MAP_MEM,
   VHSAKMT_OBJ_TYPE_MAX,
   VHSAKMT_OBJ_INVALID,
} vhsakmt_object_type_t;

/* Get the string name of an object type */
const char *vhsakmt_object_type_name(vhsakmt_object_type_t type);

struct vhsakmt_object {
   struct vhsakmt_base_object base;

   HSAKMT_BO_HANDLE bo;

   uint32_t flags;
   uint32_t map_info;
   bool exported : 1;
   bool exportable : 1;
   bool cpu_mapped : 1;
   bool guest_removed : 1;
   bool imported : 1;
   bool gpu_mapped : 1;
   bool userptr_alias : 1;
   bool userptr_registered : 1;
   bool registration_releasing : 1;
   bool userptr_unmapped : 1;
   bool userptr_deregistered : 1;
   bool owns_mapping : 1;
   bool va_exported : 1;
   struct virgl_resource *res;
   struct vhsakmt_context *owner_ctx;
   struct vhsakmt_usage charge;
   uint32_t sdma_node;
   bool accounted;
   bool cleanup_failed;
   bool cleanup_blocked;
   uint32_t cleanup_retries;
   uint64_t cleanup_retry_after_ns;
   bool native_allocated;
   bool native_memory_freed;
   bool native_memory_unmapped;
   /*
    * Guest GPU memory is backed only by the execution KFD process. Importing
    * a KFD-exported BO into another KFD process on the same device would
    * share one GEM handle, which each KFD free path deletes.
    */
   bool exec_owned;
   bool reservation_only;
   struct vhsakmt_kfd_bo exec_bo;
   uint32_t info_node;
   bool trap_bound;
   void *registered_address;
   uint64_t registered_size;
   unsigned resource_refs;

   uint64_t va;

   int fd;

   vHsaQueueResource *queue;
   struct vhsakmt_object *queue_obj;
   struct vhsakmt_object *queue_rw_mem;
   struct vhsakmt_object *queue_mem;

   struct vhsakmt_object *scratch_owner;
   struct list_head scratch_alloc_link;
   struct list_head scratch_map_link;
   struct list_head scratch_maps;
   struct list_head va_op_mappings;

   amdgpu_bo_handle import_handle;
   uint64_t exec_import_handle;
   uint64_t export_offset;
   uint64_t import_size;
   /* The guest imports per agent and sends a free for every reference. */
   uint64_t import_device_id;
   uint32_t import_refs;

   unsigned vm_flags;
   vhsakmt_object_type_t type;
   struct iovec *iov;
   int iov_count;
};
DEFINE_CAST(vhsakmt_base_object, vhsakmt_object)

static inline bool
vhsakmt_device_is_gpu_node(struct vhsakmt_node *n)
{
   return n->node_props.KFDGpuID != 0;
}

bool vhsakmt_context_init(struct vhsakmt_context *ctx, int fd,
                          const struct vhsakmt_ccmd *ccmd_dispatch,
                          unsigned int dispatch_size);

int vhsakmt_context_deinit(struct vhsakmt_context *ctx);

void vhsakmt_context_fence_retire(struct virgl_context *vctx, uint32_t ring_idx,
                                  uint64_t fence_id);

void *vhsakmt_context_rsp(struct vhsakmt_context *ctx,
                          const struct vdrm_ccmd_req *hdr, size_t len);

int vhsakmt_context_get_shmem_blob(struct vhsakmt_context *ctx,
                                   const char *name, size_t shmem_size,
                                   uint64_t blob_size, uint32_t blob_flags,
                                   struct virgl_context_blob *blob);

bool vhsakmt_context_blob_id_valid(struct vhsakmt_context *ctx,
                                   uint32_t blob_id);

struct vhsakmt_object *
vhsakmt_context_retrieve_object_from_blob_id(struct vhsakmt_context *ctx,
                                             uint64_t blob_id);

void vhsakmt_context_object_set_blob_id(struct vhsakmt_context *ctx,
                                        struct vhsakmt_object *obj,
                                        uint32_t blob_id);

void vhsakmt_context_object_set_res_id(struct vhsakmt_context *ctx,
                                       struct vhsakmt_object *obj,
                                       uint32_t res_id);

struct vhsakmt_object *
vhsakmt_context_get_object_from_res_id(struct vhsakmt_context *ctx,
                                       uint32_t res_id);

bool vhsakmt_context_res_id_unused(struct vhsakmt_context *ctx,
                                   uint32_t res_id);

struct vhsakmt_object *
vhsakmt_context_object_create(HSAKMT_BO_HANDLE handle,
                               uint32_t flags,
                               uint64_t size,
                               vhsakmt_object_type_t type);

bool vhsakmt_quota_reserve(struct vhsakmt_context *ctx,
                          const struct vhsakmt_usage *charge);
void vhsakmt_quota_release(struct vhsakmt_context *ctx,
                          const struct vhsakmt_usage *charge);
bool vhsakmt_object_charge(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                           const struct vhsakmt_usage *charge);
void vhsakmt_object_uncharge(struct vhsakmt_object *obj);
void vhsakmt_object_cleanup_failed(struct vhsakmt_object *obj);
int vhsakmt_object_cleanup_ready(struct vhsakmt_object *obj);
uint64_t vhsakmt_retry_clock(void);
bool vhsakmt_queue_charge(struct vhsakmt_context *ctx, struct vhsakmt_object *obj,
                          uint32_t node_id, bool sdma);

void vhsakmt_context_free_object(struct vhsakmt_base_context *bctx,
                                  struct vhsakmt_base_object *bobj);

void vhsakmt_object_release_resource(void *owner);

void vhsakmt_retry_pending_contexts(void);

struct vhsakmt_node *
vhsakmt_device_get_node(struct vhsakmt_backend *b, uint32_t node_id);

struct vhsakmt_backend *
vhsakmt_device_backend(void);

#ifdef USE_HSAKMT_CTX_API
struct vhsakmt_node *
vhsakmt_device_ctx_get_node(struct vhsakmt_context *ctx, uint32_t node_id);
#endif

#define VHSA_RSP_ALLOC(ctx, hdr, size)                                         \
   rsp = vhsakmt_context_rsp(ctx, hdr, size);                                  \
   if (!rsp) {                                                                 \
      return -ENOMEM;                                                          \
   } else                                                                      \
      do {                                                                     \
      } while (false)

#define VHSA_VAMGR (vhsakmt_device_backend()->vamgr)

static inline amdgpu_device_handle
vhsakmt_context_get_drm_device(const struct vhsakmt_context *ctx, uint64_t device_id)
{
   if (!ctx || ctx->destroying || !ctx->drm_devices || !device_id ||
       device_id > ctx->drm_device_count)
      return NULL;
   return ctx->drm_devices[device_id - 1];
}

static inline bool
vhsakmt_payload_fits(const struct vhsakmt_ccmd_req *req, size_t fixed_size,
                     uint64_t count, size_t element_size, uint64_t max_count)
{
   return element_size && req->len >= fixed_size && count <= max_count &&
          count <= (req->len - fixed_size) / element_size;
}

#endif /* ENABLE_ROCM */

#endif /* HSAKMT_CONTEXT_H_ */
