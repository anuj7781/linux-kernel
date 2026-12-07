/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Pavel Begunkov <asml.silence@gmail.com>
 */

#ifndef _NVME_PCI_DMABUF_H
#define _NVME_PCI_DMABUF_H

#include <linux/dma-buf-io.h>

#include "nvme.h"

struct nvme_dma_buf_list {
	struct list_head ctxs;
	struct mutex lock;
	bool dead;
};

struct nvme_dma_buf_io_ctx {
	struct dma_buf_attachment *attach;
	struct nvme_dma_buf_list *buf_list;
	struct dma_buf_io_ctx *base;
	struct nvme_ctrl *ctrl;
	struct list_head list;
};

/* PRP entries in a controller page, the unit a PRP list must stay within */
#define NVME_DMABUF_PRPS_PER_PAGE	(NVME_CTRL_PAGE_SIZE / sizeof(__le64))
/* PRP entries in a chunk, which is one allocation of PAGE_SIZE */
#define NVME_DMABUF_PRPS_PER_CHUNK	(PAGE_SIZE / sizeof(__le64))

struct nvme_dmabuf_prp_chunk {
	__le64 *prps;
	dma_addr_t dma;
};

struct nvme_dmabuf_map {
	struct dma_buf_io_map base;
	struct sg_table *sgt;
	/* precomputed PRP list of the whole buffer, NULL if not built */
	struct nvme_dmabuf_prp_chunk *prp_chunks;
	unsigned int nr_prp_chunks;
	unsigned nr_entries;
	dma_addr_t dma_list[] __counted_by(nr_entries);
};

static inline struct nvme_dmabuf_map *to_nvme_dmabuf_map(
	struct dma_buf_io_map *map)
{
	return container_of(map, struct nvme_dmabuf_map, base);
}

static inline struct nvme_dmabuf_map *nvme_req_to_map(struct request *req)
{
	struct dma_buf_io_map *map = req->bio->bi_dmabuf_map;

	return to_nvme_dmabuf_map(map);
}

/* DMA address of the precomputed PRP entry for page @idx of the buffer */
static inline dma_addr_t nvme_dmabuf_prp_dma(struct nvme_dmabuf_map *map,
		unsigned int idx)
{
	struct nvme_dmabuf_prp_chunk *chunk =
		&map->prp_chunks[idx / NVME_DMABUF_PRPS_PER_CHUNK];

	return chunk->dma + (idx % NVME_DMABUF_PRPS_PER_CHUNK) * sizeof(__le64);
}

void __nvme_pci_remove_dmabuf(struct nvme_dma_buf_list *list);
int __nvme_init_dma_buf_io_ctx(struct nvme_ctrl *ctrl,
		struct nvme_dma_buf_list *buf_list,
		struct dma_buf_io_ctx *ctx);

static inline void nvme_pci_remove_dmabuf(struct nvme_dma_buf_list *list)
{
	if (IS_ENABLED(CONFIG_DMA_SHARED_BUFFER))
		__nvme_pci_remove_dmabuf(list);
}

static inline int nvme_init_dma_buf_io_ctx(struct nvme_ctrl *ctrl,
		struct nvme_dma_buf_list *buf_list,
		struct dma_buf_io_ctx *ctx)
{
	if (!IS_ENABLED(CONFIG_DMA_SHARED_BUFFER))
		return -EOPNOTSUPP;
	return __nvme_init_dma_buf_io_ctx(ctrl, buf_list, ctx);
}

static inline void nvme_init_buf_list(struct nvme_dma_buf_list *buf_list)
{
	INIT_LIST_HEAD(&buf_list->ctxs);
	mutex_init(&buf_list->lock);
	buf_list->dead = false;
}


#endif /* _NVME_PCI_DMABUF_H */
