/*
 * Copyright 2025 Advanced Micro Devices, Inc
 * SPDX-License-Identifier: MIT
 */

#ifndef HSAKMT_QUERY_H
#define HSAKMT_QUERY_H

#include "hsakmt_context.h"

int vhsakmt_ccmd_query_info(struct vhsakmt_base_context *bctx,
                            struct vhsakmt_ccmd_req *hdr);

HSAKMT_STATUS vhsakmt_runtime_enable(struct vhsakmt_context *ctx, bool setup_ttmp);
HSAKMT_STATUS vhsakmt_runtime_disable(struct vhsakmt_context *ctx);

#endif /* HSAKMT_QUERY_H */
