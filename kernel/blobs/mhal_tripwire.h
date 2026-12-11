/* SPDX-License-Identifier: GPL-2.0 */
/* Tripwire helper of mhal (scripts/relink.py --tripwire), see mhal_tripwire.c */
#ifndef MHAL_TRIPWIRE_H
#define MHAL_TRIPWIRE_H

struct osm_tw {
	const char *name;
	int hit;
};

void osm_tripwire_hit(struct osm_tw *tw, void *caller);

#endif
