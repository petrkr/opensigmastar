/* SPDX-License-Identifier: GPL-2.0 */
#ifndef OSM_ISP_ALLOC_H
#define OSM_ISP_ALLOC_H

/*
 * Callback table for MHalVpeCreateIspInstance (instance config +0x1c, mhal copies it to its
 * context at +0x50..+0x60 and keeps calling it for the lifetime of the mhal module): five
 * function pointers in the order Alloc, Free, Map, UnMap, FlushCache, implemented in
 * isp_alloc.c. Lives in osm_sstar because mhal depends on it and never outlives it.
 */
const void *osm_isp_alloc_table(void);

/* osm_sstar module init/exit */
void osm_isp_alloc_exit(void);

#endif
