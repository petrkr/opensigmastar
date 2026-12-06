#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0
"""Relink a vendor Linux 4.9 module into an object for the current kernel.

The vendor module is turned into ``<name>_blob.o_shipped``:

- ``.gnu.linkonce.this_module``, ``.modinfo``, ``__versions`` and
  ``__ksymtab*`` are removed (the wrapper provides the current layouts),
  ``__this_module`` becomes undefined so ``__param`` resolves to the
  wrapper's module
- ``init_module``/``cleanup_module`` are renamed to
  ``osm_<name>_blob_init``/``osm_<name>_blob_exit``
- kernel symbols are renamed to compat symbols (``--redefine-syms``)
- ``.init.text``/``.exit.text`` become ``.text.osm.init``/``.text.osm.exit``,
  the vendor code calls them after init
- Thumb-2 phys-to-virt stubs (``.pv_table``) are patched with a fixed
  offset, the current kernel patches a different instruction sequence

``<name>_wrap.c`` is generated next to it: module init/exit calling the
blob through the compat entry helpers, and the exports of the blob.
"""

import argparse
import fnmatch
import os
import struct
import subprocess
import sys

SHN_UNDEF = 0
SHT_SYMTAB = 2
SHT_REL = 9

# mhal VIF/CSI cut (--vif): the 22 MHal_VIF_* imports of mi_vif/mi_vpe and the
# internal entry points that the sensor, ISP and ISRCB code of mhal call (checked
# on the relocations of mhal.ko, kernel/blobs/mhal_vif_*.c has the prototypes)
VIF_CUT = (
    'MHal_VIF_ChnDisable', 'MHal_VIF_ChnEnable', 'MHal_VIF_ChnQuery',
    'MHal_VIF_ChnReset', 'MHal_VIF_ChnSetConfig', 'MHal_VIF_Deinit',
    'MHal_VIF_DequeueFrameBuffer', 'MHal_VIF_DevDisable', 'MHal_VIF_DevEnable',
    'MHal_VIF_DevSetConfig', 'MHal_VIF_GetInputMask',
    'MHal_VIF_GetVIFDev2SensorPadMux', 'MHal_VIF_Init', 'MHal_VIF_InputMask',
    'MHal_VIF_QueryFrames', 'MHal_VIF_QueueFrameBuffer',
    'MHal_VIF_RegisterEventCallback', 'MHal_VIF_RegisterGetPtsCallback',
    'MHal_VIF_SetVIFDev2SensorPadMux', 'MHal_VIF_StopMCU',
    'MHal_VIF_SubChnQuery', 'MHal_Vif_GetSensorFrmCnt64',
    'DrvVif_ChnID2DevID', 'DrvVif_Dev2ChnID', 'DrvVif_GetDev2SNRPadID',
    'DrvVif_GetSensorFrmCnt64', 'DrvVif_Init', 'DrvVif_IntGet', 'DrvVif_InputMask',
    'DrvVif_InputMaskFrameSync', 'DrvVif_QueryMCLK', 'DrvVif_SNRPad2DevID',
    'DrvVif_SensorPdwn', 'DrvVif_SensorReset', 'DrvVif_SetDev2SNRPadMap',
    'DrvVif_SetLineCntHit_MaskChange', 'DrvVif_SetMclk',
    'DrvVif_SetSelectSource', 'DrvVif_SetIOPad',
    'Drv_CSIQueryLaneNum', 'Drv_CSISetClk', 'Drv_CSISetHDRMode',
    'Drv_CSISetLane', 'Drv_CSISetClkDataSkip', 'Drv_CSISetLongPacket',
)

# mhal SCL cut (--scl): the 17 MHalVpe*Scl* entry points that mi_vpe imports
# (checked on the relocations of mi_vpe and mhal: nothing else outside the SCL
# code calls them; kernel/blobs/mhal_scl_*.c has the prototypes)
SCL_CUT = (
    'MHalVpeCreateSclInstance', 'MHalVpeDestroySclInstance', 'MHalVpeSclCheckIrq',
    'MHalVpeSclClearIrq', 'MHalVpeSclDbgLevel', 'MHalVpeSclDmaPortConfig',
    'MHalVpeSclEnableIrq', 'MHalVpeSclGetActiveBuf', 'MHalVpeSclGetIrqNum',
    'MHalVpeSclGetQpHistogram', 'MHalVpeSclInputConfig',
    'MHalVpeSclPortMirrorFlipConfig', 'MHalVpeSclPortSizeConfig',
    'MHalVpeSclPreCropConfig', 'MHalVpeSclProcess', 'MHalVpeSclReset',
    'MHalVpeSclSetWaitDone',
)

# mhal JPE cut (--jpe): the 15 MHAL_JPE_* entry points that mi_venc imports
# (through its codec ops table); inside mhal only jpe_probe calls
# MHAL_JPE_CreateDevice/DestroyDevice. kernel/blobs/mhal_jpe_*.c has the prototypes
JPE_CUT = (
    'MHAL_JPE_BarrierOneFrame', 'MHAL_JPE_CheckInstanceStatus',
    'MHAL_JPE_CreateDevice', 'MHAL_JPE_CreateInstance', 'MHAL_JPE_DestroyDevice',
    'MHAL_JPE_DestroyInstance', 'MHAL_JPE_EncodeAddOutBuff', 'MHAL_JPE_EncodeCancel',
    'MHAL_JPE_EncodeFrameDone', 'MHAL_JPE_EncodeOneFrame', 'MHAL_JPE_GetDevConfig',
    'MHAL_JPE_GetEngStatus', 'MHAL_JPE_GetParam', 'MHAL_JPE_IsrProc',
    'MHAL_JPE_QueryBufSize', 'MHAL_JPE_SetParam',
)

# mhal VENC cut (--venc): the 15 MHAL_MFE_* (H.264) and 15 MHAL_MHE_* (H.265)
# entry points that mi_venc imports, plus the two EncodeCancel that it does not;
# all are thin forwards to MHAL_VENC_Wrapper_* and nothing inside mhal calls
# them. kernel/blobs/mhal_venc_*.c has the prototypes
VENC_FUNCS = (
    'CheckInstanceStatus', 'CreateDevice', 'CreateInstance', 'DestroyDevice',
    'DestroyInstance', 'EncodeAddOutBuff', 'EncodeCancel', 'EncodeFrameDone',
    'EncodeOneFrame', 'GetDevConfig', 'GetEngStatus', 'GetParam', 'IsrProc',
    'QueryBufSize', 'SetDevConfig', 'SetParam',
)
VENC_CUT = tuple('MHAL_%s_%s' % (c, f) for c in ('MFE', 'MHE') for f in VENC_FUNCS)

REMOVE = ('.gnu.linkonce.this_module', '.modinfo', '__versions',
          '__ksymtab', '__ksymtab_gpl', '__ksymtab_strings', '.pv_table')


class Elf:
    def __init__(self, data):
        self.data = bytearray(data)
        if self.data[:4] != b'\x7fELF' or self.data[4] != 1 or self.data[5] != 1:
            sys.exit('not an ELF32 little endian object')
        (self.shoff,) = struct.unpack_from('<I', self.data, 0x20)
        self.shentsize, self.shnum, self.shstrndx = struct.unpack_from('<HHH', self.data, 0x2e)
        self.sh = [struct.unpack_from('<10I', self.data, self.shoff + i * self.shentsize)
                   for i in range(self.shnum)]
        strtab = self.sh[self.shstrndx]
        self.names = [self.cstr(strtab[4] + s[0]) for s in self.sh]

    def cstr(self, off):
        return self.data[off:self.data.index(b'\0', off)].decode()

    def section(self, name):
        if name not in self.names:
            return None, None
        i = self.names.index(name)
        return i, self.sh[i]

    def body(self, name):
        _, s = self.section(name)
        return None if s is None else bytes(self.data[s[4]:s[4] + s[5]])

    def symbols(self):
        """Yield (file offset of the entry, name, value, size, info, shndx)."""
        for s in self.sh:
            if s[1] != SHT_SYMTAB:
                continue
            strtab = self.sh[s[6]]
            for off in range(s[4], s[4] + s[5], 16):
                n, v, sz, info, oth, ndx = struct.unpack_from('<IIIBBH', self.data, off)
                yield off, self.cstr(strtab[4] + n), v, sz, info, ndx

    def undefine(self, name):
        for off, n, _, _, info, ndx in self.symbols():
            if n == name and ndx != SHN_UNDEF:
                # global, no type, undefined
                struct.pack_into('<IIBBH', self.data, off + 4, 0, 0, 0x10, 0, SHN_UNDEF)
                return True
        return False


def thumb_modimm(value):
    """Encode a Thumb-2 modified immediate (rotated 8 bit forms only)."""
    for rot in range(8, 32):
        imm8 = ((value << rot) | (value >> (32 - rot))) & 0xffffffff
        if imm8 < 0x100 and imm8 & 0x80:
            return rot << 7 | (imm8 & 0x7f)
    sys.exit('pv offset 0x%08x is not encodable' % value)


def patch_pv(elf, pv_offset):
    """Patch the 4.9 Thumb-2 'add/sub.w rd, rn, #0x81000000' stubs."""
    table = elf.body('.pv_table')
    if table is None:
        return 0
    _, rel = elf.section('.rel.pv_table')
    _, text = elf.section('.text')
    symtab = list(elf.symbols())
    for i in range(0, len(table), 4):
        (addend,) = struct.unpack_from('<I', table, i)
        r_off, r_info = struct.unpack_from('<II', elf.data, rel[4] + (i // 4) * 8)
        if r_off != i or symtab[r_info >> 8][1] != '' or symtab[r_info >> 8][5] != elf.names.index('.text'):
            sys.exit('unexpected .pv_table relocation at %d' % i)
        insn = text[4] + addend
        hw1, hw2 = struct.unpack_from('<HH', elf.data, insn)
        if hw1 & 0xfa00 != 0xf000 or hw2 & 0x8000:
            sys.exit('unexpected pv stub 0x%04x 0x%04x at .text+0x%x' % (hw1, hw2, addend))
        enc = thumb_modimm(0x81000000)
        if (hw1 >> 10 & 1) << 11 | (hw2 >> 12 & 7) << 8 | (hw2 & 0xff) != enc:
            sys.exit('pv stub at .text+0x%x is not #0x81000000' % addend)
        enc = thumb_modimm(pv_offset)
        hw1 = hw1 & ~0x0400 | (enc >> 11 & 1) << 10
        hw2 = hw2 & ~0x70ff | (enc >> 8 & 7) << 12 | (enc & 0xff)
        struct.pack_into('<HH', elf.data, insn, hw1, hw2)
    return len(table) // 4


def ksyms(elf):
    strings = elf.body('__ksymtab_strings') or b''
    return sorted({s.decode() for s in strings.split(b'\0') if s})


WRAP = '''\
// SPDX-License-Identifier: GPL-2.0
/* Generated by scripts/relink.py from {src}, do not edit. */
#include <linux/module.h>
#include "osm_compat.h"

int osm_{name}_blob_init(void);
{exit_decl}
static int __init osm_{name}_init(void)
{{
	struct osm_entry e;
	int ret;

	osm_enter(&e);
	ret = osm_{name}_blob_init();
	osm_leave(&e);
	return ret;
}}
module_init(osm_{name}_init);
{exit_def}
{exports}
MODULE_LICENSE("{license}");
MODULE_DESCRIPTION("{desc}");
'''

MHAL_RIU_STUB = '''
/* The post-link patcher redirects one legacy RIU helper here. */
extern void __iomem *osm_riu;
static __used __naked void osm_mhal_riu_r0(void)
{
	asm volatile(
		"mov r3, lr\\n"
		"mov lr, ip\\n"
		"lsl.w r0, r0, #1\\n"
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r0, r0, ip\\n"
		"bx r3\\n");
}

static __used __naked void osm_mhal_riu_mov_r3(void)
{
	asm volatile(
		"ldr r3, =osm_riu\\n"
		"ldr r3, [r3]\\n"
		"b.w .\\n");
}

static __used __naked void osm_mhal_riu_add_r0(void)
{
	asm volatile(
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r0, r0, ip\\n"
		"bx lr\\n");
}

static __used __naked void osm_mhal_riu_add_r4(void)
{
	asm volatile(
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r4, r4, ip\\n"
		"bx lr\\n");
}

static __used __naked void osm_mhal_riu_add_r3(void)
{
	asm volatile(
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r3, r3, ip\\n"
		"bx lr\\n");
}

/* HAL_CMDQ stores legacy 0xfdxxxxxx bank bases in a BSS table after load. */
static __used __naked void osm_mhal_riu_cmdq_r2(void)
{
	asm volatile(
		"movw ip, #0\\n"
		"movt ip, #0xfd00\\n"
		"sub.w r2, r2, ip\\n"
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r2, r2, ip\\n"
		"add.w r1, r2, #0x200000\\n"
		"bx lr\\n");
}

static __used __naked void osm_mhal_riu_cmdq_field_r2(void)
{
	asm volatile(
		"add.w r2, r1, r2, lsl #1\\n"
		"movw ip, #0\\n"
		"movt ip, #0xfd00\\n"
		"sub.w r2, r2, ip\\n"
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r2, r2, ip\\n"
		"bx lr\\n");
}

/* Direct read helpers need r3 = osm_riu + (r0 << 1). */
static __used __naked void osm_mhal_riu_r3_r0tmp(void)
{
	asm volatile(
		"mov r2, lr\\n"
		"lsl.w r3, r0, #1\\n"
		"ldr r0, =osm_riu\\n"
		"ldr r0, [r0]\\n"
		"add.w r3, r3, r0\\n"
		"mov lr, ip\\n"
		"bx r2\\n");
}

static __used __naked void osm_mhal_riu_r3_r1tmp(void)
{
	asm volatile(
		"mov r1, lr\\n"
		"lsl.w r3, r0, #1\\n"
		"mov lr, ip\\n"
		"ldr ip, =osm_riu\\n"
		"ldr ip, [ip]\\n"
		"add.w r3, r3, ip\\n"
		"bx r1\\n");
}
'''

EXIT = '''
static void __exit osm_{name}_exit(void)
{{
	struct osm_entry e;

	osm_enter(&e);
	osm_{name}_blob_exit();
	osm_leave(&e);
}}
module_exit(osm_{name}_exit);
'''


def modinfo(elf, key):
    for s in (elf.body('.modinfo') or b'').split(b'\0'):
        if s.startswith(key.encode() + b'='):
            return s.split(b'=', 1)[1].decode()
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('ko', help='vendor 4.9 module')
    ap.add_argument('name', help='module name')
    ap.add_argument('outdir')
    ap.add_argument('--map', help='objcopy --redefine-syms file')
    ap.add_argument('--pv-offset', type=lambda x: int(x, 0), default=0x60000000,
                    help='PHYS_OFFSET - PAGE_OFFSET (default %(default)#x)')
    ap.add_argument('--symvers', help='kernel Module.symvers, its exports are not re-exported')
    ap.add_argument('--extra-exports', help='file: "<module> <fnmatch pattern>" lines, '
                    'defined symbols of the blob to export in addition to its own exports')
    ap.add_argument('--cmdq', choices=('vendor', 'shim', 'own'), default='vendor',
                    help='mhal only: keep the blob CMDQ implementation (vendor); '
                    'shim: the MHAL_CMDQ_* entry points become undefined (so '
                    'that the calls inside mhal go through them too) and '
                    'the blob code gets the aliases __vendor_MHAL_CMDQ_*, '
                    'kernel/blobs/mhal_cmdq_shim.c defines them; own: they '
                    'become undefined and osm_cmdq provides them')
    ap.add_argument('--scl', choices=('vendor', 'shim', 'own'), default='vendor',
                    help='mhal only: keep the blob SCL implementation (vendor); '
                    'shim: the SCL_CUT entry points become undefined and the blob '
                    'code gets the aliases __vendor_<name>, kernel/blobs/mhal_scl_shim.c '
                    'defines them and forwards; own: undefined, '
                    'kernel/blobs/mhal_scl_own.c implements them')
    ap.add_argument('--vif', choices=('vendor', 'shim', 'own'), default='vendor',
                    help='mhal only: keep the blob VIF/CSI implementation (vendor); '
                    'shim: the VIF_CUT entry points become undefined and the blob '
                    'code gets the aliases __vendor_<name>, kernel/blobs/'
                    'mhal_vif_shim.c defines them and forwards; own: undefined, '
                    'kernel/blobs/mhal_vif_own.c implements them')
    ap.add_argument('--jpe', choices=('vendor', 'shim', 'own'), default='vendor',
                    help='mhal only: keep the blob JPE implementation (vendor); '
                    'shim: the JPE_CUT entry points become undefined and the blob '
                    'code gets the aliases __vendor_<name>, kernel/blobs/'
                    'mhal_jpe_shim.c defines them and forwards; own: undefined, '
                    'kernel/blobs/mhal_jpe_own.c implements them')
    ap.add_argument('--venc', choices=('vendor', 'shim', 'own'), default='vendor',
                    help='mhal only: keep the blob VENC (H.264/H.265) implementation '
                    '(vendor); shim: the VENC_CUT entry points become undefined and the '
                    'blob code gets the aliases __vendor_<name>, kernel/blobs/'
                    'mhal_venc_shim.c defines them and forwards; own: undefined, '
                    'kernel/blobs/mhal_venc_own.c implements them')
    ap.add_argument('--objcopy', default=os.environ.get('CROSS_COMPILE', '') + 'objcopy')
    a = ap.parse_args()

    elf = Elf(open(a.ko, 'rb').read())
    if a.pv_offset & 0xffffff:
        sys.exit('pv offset must be a multiple of 16 MiB')
    npv = patch_pv(elf, a.pv_offset)
    exports = ksyms(elf)
    if a.symvers:
        kernel = {l.split('\t')[1] for l in open(a.symvers)}
        exports = [s for s in exports if s not in kernel]
    names = {s[1] for s in elf.symbols() if s[5] != SHN_UNDEF}
    if a.extra_exports:
        pats = []
        for l in open(a.extra_exports):
            f = l.split('#')[0].split()
            if len(f) == 2 and f[0] == a.name:
                pats.append(f[1])
        for n in sorted(names):
            if any(fnmatch.fnmatchcase(n, p) for p in pats) and n not in exports:
                exports.append(n)
    if 'init_module' not in names:
        sys.exit('no init_module in %s' % a.ko)
    has_exit = 'cleanup_module' in names
    elf.undefine('__this_module')
    cmdq_rename = []
    if a.name == 'mhal' and a.cmdq != 'vendor':
        # the exported MHAL_CMDQ_* entry points: nothing below them is called
        # from outside the CMDQ code (checked on the relocations)
        cmdq = [s for s in exports if s.startswith('MHAL_CMDQ_')]
        if not cmdq:
            sys.exit('no MHAL_CMDQ_* exports in %s' % a.ko)
        if a.cmdq == 'shim':
            for off, n, v, _, _, ndx in list(elf.symbols()):
                if n in cmdq and ndx != SHN_UNDEF:
                    cmdq_rename.append('__vendor_%s=%s:%#x,global,function' %
                                       (n, elf.names[ndx], v))
        for s in cmdq:
            elf.undefine(s)
        exports = [s for s in exports if s not in cmdq]
    if a.name == 'mhal' and a.vif != 'vendor':
        defined = {n: (ndx, v) for _, n, v, _, _, ndx in elf.symbols() if ndx != SHN_UNDEF}
        for s in VIF_CUT:
            if s not in defined:
                sys.exit('%s: no %s' % (a.ko, s))
            if a.vif == 'shim':
                cmdq_rename.append('__vendor_%s=%s:%#x,global,function' %
                                   (s, elf.names[defined[s][0]], defined[s][1]))
            elf.undefine(s)
        exports = [s for s in exports if s not in VIF_CUT]
    if a.name == 'mhal' and a.scl != 'vendor':
        defined = {n: (ndx, v) for _, n, v, _, _, ndx in elf.symbols() if ndx != SHN_UNDEF}
        for s in SCL_CUT:
            if s not in defined:
                sys.exit('%s: no %s' % (a.ko, s))
            if a.scl == 'shim':
                cmdq_rename.append('__vendor_%s=%s:%#x,global,function' %
                                   (s, elf.names[defined[s][0]], defined[s][1]))
            elf.undefine(s)
        exports = [s for s in exports if s not in SCL_CUT]
    if a.name == 'mhal' and a.jpe != 'vendor':
        defined = {n: (ndx, v) for _, n, v, _, _, ndx in elf.symbols() if ndx != SHN_UNDEF}
        for s in JPE_CUT:
            if s not in defined:
                sys.exit('%s: no %s' % (a.ko, s))
            if a.jpe == 'shim':
                cmdq_rename.append('__vendor_%s=%s:%#x,global,function' %
                                   (s, elf.names[defined[s][0]], defined[s][1]))
            elf.undefine(s)
        exports = [s for s in exports if s not in JPE_CUT]
    if a.name == 'mhal' and a.venc != 'vendor':
        defined = {n: (ndx, v) for _, n, v, _, _, ndx in elf.symbols() if ndx != SHN_UNDEF}
        for s in VENC_CUT:
            if s not in defined:
                sys.exit('%s: no %s' % (a.ko, s))
            if a.venc == 'shim':
                cmdq_rename.append('__vendor_%s=%s:%#x,global,function' %
                                   (s, elf.names[defined[s][0]], defined[s][1]))
            elf.undefine(s)
        exports = [s for s in exports if s not in VENC_CUT]
    pats = []
    if a.name == 'mhal' and a.vif == 'own':
        pats += [(b'sstar,vif\0', b'osm,novif\0'), (b'sstar,csi\0', b'osm,nocsi\0')]
    if a.name == 'mhal' and a.jpe == 'own':
        # the blob's JPE platform driver must not bind (mhal_jpe_own.c drives the
        # hardware), same length as the original
        pats += [(b'sstar,cedric-jpe\0', b'osm,nojpe-nobind\0')]
    if a.name == 'mhal' and a.venc == 'own':
        # same for the blob's VENC platform driver (mhal_venc_own.c drives the VPU)
        pats += [(b'sstar,venc\0', b'osm,novenc\0')]
    if pats:
        # the blob drivers of the vif and csi nodes must not bind: mhal_vif_own.c
        # drives the hardware. The compatible strings in the match tables (char
        # arrays in .rodata, or string literals) get a name no node has (same
        # length, strings are only patched whole)
        for i, name in enumerate(elf.names):
            if not (name.startswith('.rodata') or name == '.data'):
                continue
            off, size = elf.sh[i][4], elf.sh[i][5]
            for old, new in pats:
                pos = elf.data.find(old, off, off + size)
                while pos >= 0:
                    if pos == off or elf.data[pos - 1] == 0:
                        elf.data[pos:pos + len(old)] = new
                    pos = elf.data.find(old, pos + 1, off + size)
    license = modinfo(elf, 'license') or 'Proprietary'
    desc = modinfo(elf, 'description') or '%s (vendor module)' % a.name

    os.makedirs(a.outdir, exist_ok=True)
    tmp = os.path.join(a.outdir, a.name + '_blob.tmp')
    out = os.path.join(a.outdir, a.name + '_blob.o_shipped')
    open(tmp, 'wb').write(elf.data)
    cmd = [a.objcopy]
    for sec in REMOVE:
        if sec in elf.names:
            cmd += ['--remove-section', sec]
        if '.rel' + sec in elf.names:
            cmd += ['--remove-section', '.rel' + sec]
    # The vendor code calls init/exit code after init (camdriver_init),
    # keep it resident
    for sec in ('.init.text', '.exit.text'):
        for pre in ('', '.ARM.exidx'):
            if pre + sec in elf.names:
                cmd += ['--rename-section', '%s%s=%s.text.osm%s' % (pre, sec, pre, sec[:5])]
    for n in cmdq_rename:
        cmd += ['--add-symbol', n]
    cmd += ['--redefine-sym', 'init_module=osm_%s_blob_init' % a.name]
    if has_exit:
        cmd += ['--redefine-sym', 'cleanup_module=osm_%s_blob_exit' % a.name]
    if a.map:
        # objcopy does not take blank lines, keep only the pairs
        pairs = [l.split('#')[0].split() for l in open(a.map)]
        with open(tmp + '.map', 'w') as f:
            f.write(''.join('%s %s\n' % tuple(p) for p in pairs if p))
        cmd += ['--redefine-syms', tmp + '.map']
    subprocess.run(cmd + [tmp, out], check=True)
    os.unlink(tmp)
    if a.map:
        os.unlink(tmp + '.map')

    with open(os.path.join(a.outdir, a.name + '_wrap.c'), 'w') as f:
        f.write(WRAP.format(
            src=os.path.basename(a.ko), name=a.name, license=license, desc=desc,
            exit_decl='void osm_%s_blob_exit(void);\n' % a.name if has_exit else '',
            exit_def=(EXIT.format(name=a.name).replace(
                'osm_mhal_blob_exit();', 'osm_vif_exit();\n\tosm_mhal_blob_exit();')
                .replace('static void __exit', 'void osm_vif_exit(void);\nstatic void __exit', 1)
                if a.name == 'mhal' and a.vif == 'own' else EXIT.format(name=a.name))
            if has_exit else '',
            exports=''.join('extern char %s[];\nEXPORT_SYMBOL(%s);\n' % (s, s)
                            for s in exports) +
            (MHAL_RIU_STUB if a.name == 'mhal' else '')))
    print('%s: %d exports, %d pv stubs, exit %s' % (a.name, len(exports), npv,
                                                     'yes' if has_exit else 'no'))


if __name__ == '__main__':
    main()
