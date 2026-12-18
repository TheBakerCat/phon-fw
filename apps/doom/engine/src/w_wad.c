/* Emacs style mode select   -*- C++ -*-
 *-----------------------------------------------------------------------------
 *
 *
 *  PrBoom: a Doom port merged with LxDoom and LSDLDoom
 *  based on BOOM, a modified and improved DOOM engine
 *  Copyright (C) 1999 by
 *  id Software, Chi Hoang, Lee Killough, Jim Flynn, Rand Phares, Ty Halderman
 *  Copyright (C) 1999-2001 by
 *  Jess Haas, Nicolas Kalkhof, Colin Phipps, Florian Schulze
 *  Copyright 2005, 2006 by
 *  Florian Schulze, Colin Phipps, Neil Stevens, Andrey Budko
 *
 *  This program is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU General Public License
 *  as published by the Free Software Foundation; either version 2
 *  of the License, or (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place - Suite 330, Boston, MA
 *  02111-1307, USA.
 *
 * DESCRIPTION:
 *      Handles WAD file header, directory, lump I/O.
 *
 *-----------------------------------------------------------------------------
 */

// use config.h if autoconf made one -- josh
#include <ctype.h>
#ifdef HAVE_CONFIG_H
#include "config.h"
#endif
#ifdef HAVE_UNISTD_H
#include <unistd.h>
#endif

#include <string.h>
#include <fcntl.h>
#include "doomtype.h"
#include "doom_iwad.h"
#include "w_wad.h"
#include "lprintf.h"
#include "phon_doom_platform.h"

typedef struct {
    uint32_t comp_size;
    uint8_t  codec;
    uint8_t  pad[3];
} phon_wad_toc_entry_t;

static const phon_wad_toc_entry_t *g_wad_toc = NULL;
static int g_wad_toc_count = 0;

/* Dedicated 4 KB flat scratch + 36 KB sprite/menu/page LZ4 cache (40 KB total SRAM).
 * Keeping 4096-byte flats isolated prevents R_DrawPlanes() from ever thrashing or
 * evicting cached sprites mid-frame on complex rooms like E1M2 Nuclear Plant. */
#define PHON_WAD_CACHE_BYTES (39u * 1024u)
#define PHON_WAD_CACHE_SLOTS 80u
#define PHON_FLAT_BYTES      4096u

typedef struct {
    int      lump;
    uint32_t ofs;
    uint32_t size;
    uint32_t last_frame;
    uint32_t lru_seq;
} phon_wad_cache_slot_t;

static uint8_t               g_wad_cache_buf[PHON_WAD_CACHE_BYTES] __attribute__((aligned(4)));
static uint8_t               g_flat_cache_buf[PHON_FLAT_BYTES] __attribute__((aligned(4)));
static int                   g_flat_cache_lump = -1;
static phon_wad_cache_slot_t g_wad_cache_slots[PHON_WAD_CACHE_SLOTS];
static uint32_t              g_wad_cache_used = 0u;
static uint32_t              g_wad_cache_slot_count = 0u;
static uint32_t              g_wad_frame_id = 1u;
static uint32_t              g_wad_lru_seq = 1u;

void phon_doom_wad_begin_frame(void)
{
    g_wad_frame_id++;
    /* Reset arena ONLY at frame boundaries so pointers returned by W_CacheLumpNum
     * (e.g. R_ProjectSprite -> vis->patch) NEVER move or invalidate mid-frame! */
    if (g_wad_cache_used > (16u * 1024u) || g_wad_cache_slot_count > (PHON_WAD_CACHE_SLOTS / 2u)) {
        g_wad_cache_used = 0u;
        g_wad_cache_slot_count = 0u;
    }
}

//
// GLOBALS
//
void ExtractFileBase (const char *path, char *dest)
{
    const char *src = path + strlen(path) - 1;
    int length;

    // back up until a \ or the start
    while (src != path && src[-1] != ':' // killough 3/22/98: allow c:filename
           && *(src-1) != '\\'
           && *(src-1) != '/')
    {
        src--;
    }

    // copy up to eight characters
    memset(dest,0,8);
    length = 0;

    while ((*src) && (*src != '.') && (++length<9))
    {
        *dest++ = toupper(*src);
        src++;
    }
    /* cph - length check removed, just truncate at 8 chars.
   * If there are 8 or more chars, we'll copy 8, and no zero termination
   */
}

//
// LUMP BASED ROUTINES.
//

//
// W_AddFile
// All files are optional, but at least one file must be
//  found (PWAD, if all required lumps are present).
// Files with a .wad extension are wadlink files
//  with multiple lumps.
// Other files are single lumps with the base filename
//  for the lump name.
//
// Reload hack removed by Lee Killough
// CPhipps - source is an enum
//
// proff - changed using pointer to wadfile_info_t
static void W_AddFile()
{
    const wadinfo_t* header = (const wadinfo_t*)&doom_iwad[0];

    if (doom_iwad_len < sizeof(wadinfo_t) || strncmp(header->identification,"IWAD",4))
        I_Error("W_AddFile: Wad file doesn't have IWAD id");
}

//Return -1 if not found.
//Pure, so it must not write anything: with an out pointer GCC tail called it
//with the address of a dead local, which overwrote a saved register.

static int PUREFUNC FindLumpByName(const char* name)
{
    const wadinfo_t* header = (const wadinfo_t*)&doom_iwad[0];
    const filelump_t* fileinfo = (const filelump_t*)&doom_iwad[header->infotableofs];

    int_64_t nameint = 0;
    strncpy((char*)&nameint, name, 8);

    for(int i = header->numlumps - 1; i >= 0; i--)
    {
        //This is a bit naughty with alignment.
        //For x86 doesn't matter because unaligned loads
        //are fine.
        //On ARM, unaligned loads are not fine but since it
        //doesn't have a 64bit load, the compiler will generate
        //32 bit loads. These vars are 32 aligned.

        int_64_t nameint2 = *(int_64_t*)fileinfo[i].name;

        if(nameint == nameint2)
            return i;
    }

    return -1;
}

static const filelump_t* PUREFUNC FindLumpByNum(int num)
{
    const wadinfo_t* header = (const wadinfo_t*)&doom_iwad[0];

    if(num < 0 || num >= header->numlumps)
        return NULL;

    const filelump_t* fileinfo = (const filelump_t*)&doom_iwad[header->infotableofs];

    return &fileinfo[num];
}

//
// W_CheckNumForName
// Returns -1 if name not found.
//
// Rewritten by Lee Killough to use hash table for performance. Significantly
// cuts down on time -- increases Doom performance over 300%. This is the
// single most important optimization of the original Doom sources, because
// lump name lookup is used so often, and the original Doom used a sequential
// search. For large wads with > 1000 lumps this meant an average of over
// 500 were probed during every search. Now the average is under 2 probes per
// search. There is no significant benefit to packing the names into longwords
// with this new hashing algorithm, because the work to do the packing is
// just as much work as simply doing the string comparisons with the new
// algorithm, which minimizes the expected number of comparisons to under 2.
//
// killough 4/17/98: add namespace parameter to prevent collisions
// between different resources such as flats, sprites, colormaps
//

int PUREFUNC W_CheckNumForName(const char *name)
{
    return FindLumpByName(name);
}

// W_GetNumForName
// Calls W_CheckNumForName, but bombs out if not found.
//
int PUREFUNC W_GetNumForName(const char* name)     // killough -- const added
{
    int i = W_CheckNumForName (name);

    if (i == -1)
        I_Error("W_GetNumForName: %.8s not found", name);

    return i;
}

const char* PUREFUNC W_GetNameForNum(int lump)
{
    const filelump_t* l = FindLumpByNum(lump);

    if(l)
    {
        return l->name;
    }

    return NULL;
}



// W_Init
// Loads each of the files in the wadfiles array.
// All files are optional, but at least one file
//  must be found.
// Files with a .wad extension are idlink files
//  with multiple lumps.
// Other files are single lumps with the base filename
//  for the lump name.
// Lump names can appear multiple times.
// The name searcher looks backwards, so a later file
//  does override all earlier ones.
//
// CPhipps - modified to use the new wadfiles array
//

void W_Init(void)
{
    // CPhipps - start with nothing

    W_AddFile();
    g_wad_toc = NULL;
    g_wad_toc_count = 0;
    g_wad_cache_used = 0u;
    g_wad_cache_slot_count = 0u;
    g_flat_cache_lump = -1;
    g_wad_frame_id = 1u;
    g_wad_lru_seq = 1u;

    const int toc_lump = W_CheckNumForName("LZ4TOC");
    if (toc_lump >= 0) {
        const filelump_t *l = FindLumpByNum(toc_lump);
        if (l != NULL && l->size >= (int)sizeof(phon_wad_toc_entry_t)) {
            g_wad_toc = (const phon_wad_toc_entry_t *)(const void *)&doom_iwad[l->filepos];
            g_wad_toc_count = l->size / (int)sizeof(phon_wad_toc_entry_t);
        }
    }
}

//
// W_LumpLength
// Returns the buffer size needed to load the given lump.
//

int PUREFUNC W_LumpLength(int lump)
{
    const filelump_t* l = FindLumpByNum(lump);

    if(l)
    {
        return l->size;
    }

    I_Error ("W_LumpLength: %d >= numlumps",lump);

    return 0;
}

const uint8_t *phon_doom_wad_get_raw(int lump, uint32_t *out_comp_size,
                                     uint32_t *out_raw_size, uint8_t *out_codec)
{
    const filelump_t *l = FindLumpByNum(lump);
    if (l == NULL) {
        if (out_comp_size != NULL) { *out_comp_size = 0u; }
        if (out_raw_size != NULL)  { *out_raw_size = 0u; }
        if (out_codec != NULL)     { *out_codec = PHON_WAD_CODEC_RAW; }
        return NULL;
    }
    const uint32_t raw_sz = (uint32_t)l->size;
    uint32_t comp_sz = raw_sz;
    uint8_t codec = PHON_WAD_CODEC_RAW;
    if (g_wad_toc != NULL && lump >= 0 && lump < g_wad_toc_count) {
        comp_sz = g_wad_toc[lump].comp_size;
        codec   = g_wad_toc[lump].codec;
    }
    if (out_comp_size != NULL) { *out_comp_size = comp_sz; }
    if (out_raw_size != NULL)  { *out_raw_size = raw_sz; }
    if (out_codec != NULL)     { *out_codec = codec; }
    return &doom_iwad[l->filepos];
}

const void* W_CacheLumpNum(int lump)
{
    uint32_t comp_sz = 0u, raw_sz = 0u;
    uint8_t codec = PHON_WAD_CODEC_RAW;
    const uint8_t *raw_ptr = phon_doom_wad_get_raw(lump, &comp_sz, &raw_sz, &codec);
    if (raw_ptr == NULL) {
        return NULL;
    }
    if (codec != PHON_WAD_CODEC_LZ4) {
        return raw_ptr;
    }

    /* Fast isolated 4 KB flat path: flats are drawn one visplane at a time and
     * never need to occupy or evict the main sprite/UI cache arena. */
    if (raw_sz == PHON_FLAT_BYTES) {
        if (g_flat_cache_lump == lump) {
            return g_flat_cache_buf;
        }
        const int dec_f = phon_doom_lz4_decompress(raw_ptr, g_flat_cache_buf, (int)comp_sz, (int)raw_sz);
        if (dec_f != (int)raw_sz) {
            I_Error("W_CacheLumpNum: flat LZ4 decode failed lump=%d rc=%d", lump, dec_f);
        }
        g_flat_cache_lump = lump;
        return g_flat_cache_buf;
    }

    for (uint32_t i = 0u; i < g_wad_cache_slot_count; ++i) {
        if (g_wad_cache_slots[i].lump == lump) {
            g_wad_cache_slots[i].last_frame = g_wad_frame_id;
            g_wad_cache_slots[i].lru_seq = ++g_wad_lru_seq;
            return &g_wad_cache_buf[g_wad_cache_slots[i].ofs];
        }
    }

    const uint32_t aligned_sz = (raw_sz + 3u) & ~3u;
    if (aligned_sz > PHON_WAD_CACHE_BYTES) {
        I_Error("W_CacheLumpNum: lump %d raw size %u > cache %u", lump, raw_sz, PHON_WAD_CACHE_BYTES);
    }
    if ((g_wad_cache_used + aligned_sz) > PHON_WAD_CACHE_BYTES ||
        g_wad_cache_slot_count >= PHON_WAD_CACHE_SLOTS) {
        /* Safe fallback for oversized fullscreen pages (TITLEPIC) or rare bursts: reset arena */
        g_wad_cache_used = 0u;
        g_wad_cache_slot_count = 0u;
    }

    uint8_t *dst = &g_wad_cache_buf[g_wad_cache_used];
    const int dec = phon_doom_lz4_decompress(raw_ptr, dst, (int)comp_sz, (int)raw_sz);
    if (dec != (int)raw_sz) {
        I_Error("W_CacheLumpNum: LZ4 decode failed lump=%d rc=%d exp=%u", lump, dec, raw_sz);
    }

    phon_wad_cache_slot_t *slot = &g_wad_cache_slots[g_wad_cache_slot_count++];
    slot->lump = lump;
    slot->ofs = g_wad_cache_used;
    slot->size = aligned_sz;
    slot->last_frame = g_wad_frame_id;
    slot->lru_seq = ++g_wad_lru_seq;
    g_wad_cache_used += aligned_sz;
    return dst;
}
