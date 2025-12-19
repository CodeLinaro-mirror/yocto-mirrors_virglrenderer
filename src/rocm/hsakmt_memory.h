/*
 * Copyright 2025 Advanced Micro Devices, Inc
 * SPDX-License-Identifier: MIT
 */

#ifndef HSAKMT_MEMORY_H
#define HSAKMT_MEMORY_H

#include "hsakmt_context.h"

int vhsakmt_ccmd_memory(struct vhsakmt_base_context *bctx, struct vhsakmt_ccmd_req *hdr);

int vhsakmt_ccmd_gl_inter(struct vhsakmt_base_context *bctx,
                          struct vhsakmt_ccmd_req *hdr);

int vhsakmt_gpu_unmap(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj);

uint64_t vhsakmt_memory_address(const struct vhsakmt_object *obj);

struct vhsakmt_object *vhsakmt_trap_memory_object(struct vhsakmt_context *ctx,
                                                 uint64_t address, uint64_t size,
                                                 uint32_t node_id, bool writable);

int vhsakmt_free_userptr(UNUSED struct vhsakmt_context *ctx, struct vhsakmt_object *obj);

int vhsakmt_merge_va_ranges_mremap(struct vhsakmt_context *ctx, void **va,
                                  const struct iovec *iov, size_t iov_count,
                                  size_t *size);

int vhsakmt_free_scratch_map_mem(struct vhsakmt_context *ctx, struct vhsakmt_object *obj);

int vhsakmt_free_scratch_reserve_mem(struct vhsakmt_context *ctx,
                                     struct vhsakmt_object *obj);

int vhsakmt_free_host_mem(struct vhsakmt_context *ctx, struct vhsakmt_object *obj);

int vhsakmt_free_dmabuf_obj(UNUSED struct vhsakmt_context *ctx,
                            struct vhsakmt_object *obj);

bool vhsakmt_check_va_valid(UNUSED struct vhsakmt_context *ctx, UNUSED uint64_t value);

#define VHSA_CHECK_VA(va)                                                      \
   if (!vhsakmt_check_va_valid(ctx, (uint64_t)va)) {                           \
      rsp->ret = -EPERM;                                                       \
      break;                                                                   \
   } else                                                                      \
      do {                                                                     \
      } while (false)

#endif /* HSAMKT_MEMORY_H */
