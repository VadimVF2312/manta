"""Synthetic disc image builders for the Manta ISO9660/UDF loader tests.

Everything here is independent of the C++ code: ISO9660 and UDF images are
assembled byte by byte so the tests exercise the real parser end to end.
Supports plain 2048-byte images and raw 2352-byte Mode 1 / Mode 2 Form 1 dumps.
"""
import struct

SECTOR = 2048


# ------------------------------------------------------------------ helpers
def _crc16(data):
    """CRC-ITU-T (poly 0x1021, init 0) used by UDF descriptor CRCs."""
    crc = 0
    for b in data:
        crc ^= (b << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def _stamp_tag(buf, ident, version=2, location=0, crc_len=None):
    """Write a UDF descriptor tag at offset 0 of buf and compute checksum/CRC."""
    if crc_len is None:
        crc_len = len(buf) - 16
    buf[0:16] = b'\x00' * 16
    struct.pack_into('<HH', buf, 0, ident, version)
    struct.pack_into('<H', buf, 6, 1)               # tagSerialNum
    struct.pack_into('<H', buf, 10, crc_len)
    struct.pack_into('<H', buf, 8, _crc16(bytes(buf[16:16 + crc_len])))
    struct.pack_into('<I', buf, 12, location & 0xFFFFFFFF)
    buf[4] = (sum(buf[0:16]) - buf[4]) & 0xFF


def _regid(ident, suffix=b''):
    b = bytearray(32)
    b[0] = 0
    b[1:1 + len(ident)] = ident
    b[24:24 + len(suffix)] = suffix
    return bytes(b)


def _charspec(ident=b'OSTA Compressed Unicode'):
    b = bytearray(64)
    b[0] = 0
    b[1:1 + len(ident)] = ident
    return bytes(b)


def _dstring(s, size):
    b = bytearray(size)
    enc = b'\x08' + s.encode('ascii')
    b[:min(size, len(enc))] = enc[:size]
    return bytes(b)


def _encode_udf_ident(name, force_utf16=False):
    if not force_utf16:
        try:
            return b'\x08' + name.encode('ascii')
        except UnicodeEncodeError:
            pass
    return b'\x10' + name.encode('utf-16-be')


def _long_ad(length, block, part=0):
    return struct.pack('<IIH', length, block, part) + b'\x00' * 6


def _short_ad(length, block, ext_type=0):
    return struct.pack('<II', ((ext_type & 3) << 30) | (length & 0x3FFFFFFF), block)


def _ext_ad(length, block, part=0):
    return struct.pack('<IIIIH', length, length, length, block, part)


def wrap_raw2352(image2048, mode=1):
    """Wrap a 2048-byte-sector image into a raw 2352-byte-sector dump."""
    if len(image2048) % SECTOR:
        raise ValueError('image size must be a multiple of 2048')
    sync = b'\x00' + b'\xFF' * 10 + b'\x00'
    out = bytearray()
    for lba in range(len(image2048) // SECTOR):
        msf = lba + 150
        header = bytes([(msf // 4500) & 0xFF, ((msf // 75) % 60) & 0xFF, (msf % 75) & 0xFF])
        data = image2048[lba * SECTOR:(lba + 1) * SECTOR]
        if mode == 1:
            sec = sync + header + b'\x01' + data
            sec += b'\x00' * (2352 - len(sec))
        elif mode == 2:
            sub = bytes([0, 0, 8, 0, 0, 0, 8, 0])  # Mode 2 Form 1, data sector
            sec = sync + header + b'\x02' + sub + data
            sec += b'\x00' * (2352 - len(sec))
        else:
            raise ValueError('unsupported raw mode')
        assert len(sec) == 2352
        out += sec
    return bytes(out)


# ------------------------------------------------------------------ ISO9660
class _IsoDir:
    def __init__(self, name, parent=None):
        self.name = name
        self.parent = parent
        self.dirs = {}
        self.files = {}
        self.size = 0


class _IsoFile:
    def __init__(self, name, data):
        self.name = name
        self.data = data
        self.lba = 0


def _iso_rec_len(name_len):
    n = 33 + name_len
    return n + (n & 1)


def _iso_dir_record(name_bytes, lba, size, flags):
    n = len(name_bytes)
    rl = _iso_rec_len(n)
    r = bytearray(rl)
    r[0] = rl
    r[1] = 0
    struct.pack_into('<I', r, 2, lba)
    struct.pack_into('>I', r, 6, lba)
    struct.pack_into('<I', r, 10, size)
    struct.pack_into('>I', r, 14, size)
    r[18:25] = bytes([126, 1, 1, 0, 0, 0, 0])   # 2026-01-01 00:00:00 GMT
    r[25] = flags & 0xFF
    struct.pack_into('<H', r, 28, 1)
    struct.pack_into('>H', r, 30, 1)
    r[32] = n
    r[33:33 + n] = name_bytes
    return bytes(r)


def write_iso9660(blocks, files, label='MANTA_TEST'):
    """Write an ISO9660 filesystem into `blocks` (bytearray).

    Layout: block 16 = Boot Record (type 0), 17 = PVD, 18 = terminator,
    19+ = directories and file data. Returns the number of blocks used.
    """
    cap = len(blocks) // SECTOR
    root = _IsoDir('')

    for raw, data in files.items():
        parts = [p for p in raw.replace('\\', '/').split('/') if p]
        if not parts:
            raise ValueError('empty path')
        cur = root
        for p in parts[:-1]:
            if p not in cur.dirs:
                cur.dirs[p] = _IsoDir(p, cur)
            cur = cur.dirs[p]
        cur.files[parts[-1]] = _IsoFile(parts[-1], bytes(data))

    def file_entries(node):
        return [node.files[k] for k in sorted(node.files)]

    def dir_entries(node):
        return [node.dirs[k] for k in sorted(node.dirs)]

    def calc_size(node):
        recs = [_iso_rec_len(1), _iso_rec_len(1)]
        recs += [_iso_rec_len(len(d.name.encode('ascii'))) for d in dir_entries(node)]
        recs += [_iso_rec_len(len(f.name.encode('ascii')) + 2) for f in file_entries(node)]
        pages = 1
        used = 0
        for r in recs:
            if used + r > SECTOR:
                pages += 1
                used = 0
            used += r
        return pages * SECTOR

    dirs = []

    def walk(node):
        dirs.append(node)
        for d in dir_entries(node):
            walk(d)

    walk(root)
    for d in dirs:
        d.size = calc_size(d)

    lba = {}
    nxt = 19                       # 16 boot record, 17 PVD, 18 terminator
    for d in dirs:
        lba[d] = nxt
        nxt += d.size // SECTOR
    for d in dirs:
        for f in file_entries(d):
            f.lba = nxt
            nxt += (len(f.data) + SECTOR - 1) // SECTOR
    if nxt > cap:
        raise ValueError(f'ISO9660 image too small: need {nxt} blocks, have {cap}')

    for d in dirs:
        for f in file_entries(d):
            off = f.lba * SECTOR
            blocks[off:off + len(f.data)] = f.data

    for d in dirs:
        parent = d.parent if d.parent is not None else root
        pages = []
        page = bytearray()

        def add(rec):
            nonlocal page
            if len(page) + len(rec) > SECTOR:
                pages.append(bytes(page).ljust(SECTOR, b'\x00'))
                page = bytearray()
            page.extend(rec)

        add(_iso_dir_record(b'\x00', lba[d], d.size, 2))
        add(_iso_dir_record(b'\x01', lba[parent], parent.size, 2))
        for ch in dir_entries(d):
            add(_iso_dir_record(ch.name.encode('ascii'), lba[ch], ch.size, 2))
        for f in file_entries(d):
            add(_iso_dir_record((f.name + ';1').encode('ascii'), f.lba, len(f.data), 0))
        if page:
            pages.append(bytes(page).ljust(SECTOR, b'\x00'))
        blob = b''.join(pages)
        if len(blob) != d.size:
            raise AssertionError('directory size mismatch')
        off = lba[d] * SECTOR
        blocks[off:off + len(blob)] = blob

    # Boot Record (type 0) to exercise descriptor scanning.
    boot = bytearray(SECTOR)
    boot[0] = 0
    boot[1:6] = b'CD001'
    boot[6] = 1
    boot[7:39] = b'EL TORITO SPECIFICATION'.ljust(32, b'\x00')
    blocks[16 * SECTOR:17 * SECTOR] = boot

    pvd = bytearray(SECTOR)
    pvd[0] = 1
    pvd[1:6] = b'CD001'
    pvd[6] = 1
    pvd[8:40] = b' ' * 32
    pvd[40:72] = label.encode('ascii').ljust(32, b' ')[:32]
    struct.pack_into('<I', pvd, 80, nxt)
    struct.pack_into('>I', pvd, 84, nxt)
    struct.pack_into('<H', pvd, 120, 1)
    struct.pack_into('>H', pvd, 122, 1)
    struct.pack_into('<H', pvd, 124, 1)
    struct.pack_into('>H', pvd, 126, 1)
    struct.pack_into('<H', pvd, 128, SECTOR)
    struct.pack_into('>H', pvd, 130, SECTOR)
    struct.pack_into('<I', pvd, 132, 10)
    struct.pack_into('>I', pvd, 136, 10)
    rootrec = _iso_dir_record(b'\x00', lba[root], root.size, 2)
    assert len(rootrec) == 34
    pvd[156:190] = rootrec
    pvd[190:318] = b' ' * 128
    pvd[318:446] = b' ' * 128
    pvd[446:574] = b' ' * 128
    pvd[574:702] = b'MANTA'.ljust(128, b' ')
    pvd[702:738] = b' ' * 36
    pvd[739:775] = b' ' * 36
    pvd[776:813] = b' ' * 37
    pvd[813:830] = b'2026010100000000\x00'
    pvd[830:847] = b'2026010100000000\x00'
    pvd[847:864] = b'0' * 16 + b'\x00'
    pvd[864:881] = b'0' * 16 + b'\x00'
    pvd[881] = 1
    blocks[17 * SECTOR:18 * SECTOR] = pvd

    term = bytearray(SECTOR)
    term[0] = 0xFF
    term[1:6] = b'CD001'
    term[6] = 1
    blocks[18 * SECTOR:19 * SECTOR] = term
    return nxt


def build_iso9660(files, label='MANTA_TEST'):
    blocks = bytearray(512 * SECTOR)
    used = write_iso9660(blocks, files, label=label)
    return bytes(blocks[:used * SECTOR])


# ------------------------------------------------------------------ UDF
class _UdfDir:
    def __init__(self, name, parent=None):
        self.name = name
        self.parent = parent
        self.dirs = {}
        self.files = {}
        self.fe_block = 0


class _UdfFile:
    def __init__(self, name, data, parent, path):
        self.name = name
        self.data = data
        self.parent = parent
        self.path = path
        self.fe_block = 0
        self.mode = 'short'


def write_udf(blocks, files, *,
              vds_loc=32, part_start=300,
              tag_version=2, efe=False, default_ad='short', modes=None,
              root_inline=False, split=True, anchor='main',
              volume_id='MANTA_UDF', utf16=False, udf_rev=None,
              reserve_vds_loc=None):
    """Write a UDF 1.02/2.01 filesystem into `blocks` (bytearray).

    Files live in a single physical partition mapped by one Type 1 partition
    map. `modes` selects per-file allocation descriptor style:
    'short', 'long', 'extended', 'inline' or 'aed' (short_ad + continuation).
    `utf16` stores all file identifiers with compression ID 16 (UTF-16BE).
    """
    if udf_rev is None:
        udf_rev = 0x0201 if tag_version == 3 else 0x0102
    modes = dict(modes or {})
    total_blocks = len(blocks) // SECTOR
    if part_start <= 0 or part_start >= total_blocks:
        raise ValueError('bad UDF partition start')
    part_len = total_blocks - part_start
    alloc_next = part_start + 1          # partition block 0 = File Set Descriptor

    def alloc(n=1, what='block'):
        nonlocal alloc_next
        if n <= 0 or alloc_next + n > total_blocks:
            raise ValueError(f'UDF image out of space while allocating {what}')
        b = alloc_next
        alloc_next += n
        return b

    root = _UdfDir('')
    all_files = []

    for raw, data in files.items():
        parts = [p for p in raw.replace('\\', '/').split('/') if p]
        if not parts:
            raise ValueError('empty path')
        cur = root
        for p in parts[:-1]:
            if p not in cur.dirs:
                cur.dirs[p] = _UdfDir(p, cur)
            cur = cur.dirs[p]
        cur.files[parts[-1]] = _UdfFile(parts[-1], bytes(data), cur, '/'.join(parts))

    dirs = []

    def walk_dirs(n):
        dirs.append(n)
        for d in sorted(n.dirs.values(), key=lambda x: x.name):
            walk_dirs(d)

    walk_dirs(root)
    for d in dirs:
        for name in sorted(d.files):
            f = d.files[name]
            all_files.append(f)
            f.mode = modes.get(f.path, default_ad)

    # Reserve one ICB block for every directory and file first.
    for d in dirs:
        d.fe_block = alloc(what='dir FE')
    for f in all_files:
        f.fe_block = alloc(what='file FE')

    def dir_mode(d):
        if d is root and root_inline:
            return 'inline'
        return default_ad if default_ad in ('short', 'long', 'extended') else 'short'

    def long_ad_ext(ad_type, length, block_abs, ext_type=0):
        block = block_abs - part_start
        field = ((ext_type & 3) << 30) | (length & 0x3FFFFFFF)
        if ad_type == 0:
            return struct.pack('<II', field, block)
        if ad_type == 1:
            return struct.pack('<IIH', field, block, 0) + b'\x00' * 6
        if ad_type == 2:
            return struct.pack('<IIIIH', field, length, length, block, 0)
        raise ValueError('bad ad type')

    def ad_type_for(mode):
        return {'short': 0, 'long': 1, 'extended': 2, 'aed': 0, 'inline': 3}[mode]

    # ---- directory contents (File Identifier Descriptors)
    def build_fid(name, fe_block, chars):
        raw = _encode_udf_ident(name, utf16) if isinstance(name, str) else name
        total = 38 + len(raw)
        padded = (total + 3) & ~3
        b = bytearray(padded)
        struct.pack_into('<H', b, 16, 1)               # fileVersionNum
        b[18] = chars
        b[19] = len(raw)
        b[20:36] = _long_ad(SECTOR, fe_block - part_start, 0)
        struct.pack_into('<H', b, 36, 0)               # lengthOfImpUse
        b[38:38 + len(raw)] = raw
        _stamp_tag(b, 0x0101, tag_version, 0, crc_len=padded - 16)
        return bytes(b)

    def pack_records(records, pad_to_block):
        pages = []
        cur = bytearray()
        for rec in records:
            if len(cur) + len(rec) > SECTOR:
                pages.append(bytes(cur).ljust(SECTOR, b'\x00'))
                cur = bytearray()
            cur.extend(rec)
        if cur or not pages:
            if pad_to_block:
                cur.extend(b'\x00' * (SECTOR - len(cur)))
            pages.append(bytes(cur))
        return b''.join(pages)

    dir_blobs = {}
    dir_inline = {}
    for d in dirs:
        parent_fe = d.fe_block if d is root else d.parent.fe_block
        recs = [
            build_fid(b'', parent_fe, 0x08),           # parent entry (skipped)
            build_fid('DELETED.TXT', d.fe_block, 0x04),  # deleted entry (skipped)
        ]
        for ch in sorted(d.dirs.values(), key=lambda x: x.name):
            recs.append(build_fid(ch.name, ch.fe_block, 0x02))
        for name in sorted(d.files):
            recs.append(build_fid(name, d.files[name].fe_block, 0x00))
        if dir_mode(d) == 'inline':
            blob = pack_records(recs, pad_to_block=False)
            if len(blob) > 1700:
                raise ValueError('inline directory too large')
            dir_inline[d] = blob
        else:
            blob = pack_records(recs, pad_to_block=True)
            nblocks = len(blob) // SECTOR
            first = alloc(nblocks, what='directory data')
            dir_blobs[d] = (first, blob)
            blocks[first * SECTOR:first * SECTOR + len(blob)] = blob

    # ---- file data extents
    for f in all_files:
        mode = f.mode
        if mode == 'inline':
            f.inline_data = f.data
            continue
        if mode not in ('short', 'long', 'extended', 'aed'):
            raise ValueError(f'unknown allocation mode {mode!r}')
        if split and len(f.data) > SECTOR:
            chunks = [f.data[i:i + SECTOR] for i in range(0, len(f.data), SECTOR)]
        else:
            chunks = [f.data] if len(f.data) else []
        f.chunks = []
        for i, ch in enumerate(chunks):
            need_after = (i + 1 < len(chunks)) or (mode == 'aed')
            nblocks = max(1, (len(ch) + SECTOR - 1) // SECTOR)
            b = alloc(nblocks, what=f'data of {f.path}')
            if need_after:
                alloc(1, what='extent gap')           # keep extents non-contiguous
            f.chunks.append((b, len(ch)))
        if mode == 'aed':
            f.aed_block = alloc(what='AED')

    # ---- File Entries / Extended File Entries
    def build_fe(unique_id, file_type, parent_fe_block, fe_block, info_len,
                 ad_type, ad_area):
        base = 216 if efe else 176
        if base + len(ad_area) > SECTOR:
            raise ValueError('allocation descriptors do not fit in ICB')
        b = bytearray(SECTOR)
        b[27] = file_type
        struct.pack_into('<H', b, 20, 4)               # strategyType = 4 (ICB)
        struct.pack_into('<H', b, 24, 1)               # numEntries
        struct.pack_into('<I', b, 28, parent_fe_block - part_start)
        struct.pack_into('<H', b, 32, 0)               # parent partition ref
        struct.pack_into('<H', b, 34, ad_type)         # ICB flags (low 3 = AD type)
        struct.pack_into('<H', b, 48, 1)               # fileLinkCount
        struct.pack_into('<Q', b, 56, info_len)
        recorded_blocks = 0 if ad_type == 3 else (info_len + SECTOR - 1) // SECTOR
        if efe:
            struct.pack_into('<Q', b, 64, info_len)    # objectSize
            struct.pack_into('<Q', b, 72, recorded_blocks)
            struct.pack_into('<I', b, 128, 1)          # checkpoint
            b[168:200] = _regid(b'*manta test')
            struct.pack_into('<Q', b, 200, unique_id)
            struct.pack_into('<I', b, 208, 0)          # lengthExtendedAttr
            struct.pack_into('<I', b, 212, len(ad_area))
        else:
            struct.pack_into('<Q', b, 64, recorded_blocks)
            struct.pack_into('<I', b, 108, 1)          # checkpoint
            b[128:160] = _regid(b'*manta test')
            struct.pack_into('<Q', b, 160, unique_id)
            struct.pack_into('<I', b, 168, 0)
            struct.pack_into('<I', b, 172, len(ad_area))
        b[base:base + len(ad_area)] = ad_area
        crc_len = (base - 16) + len(ad_area)
        _stamp_tag(b, 0x010A if efe else 0x0105, tag_version,
                   fe_block - part_start, crc_len=crc_len)
        return bytes(b)

    uid = 1
    for d in dirs:
        parent_fe = d.fe_block if d is root else d.parent.fe_block
        if dir_mode(d) == 'inline':
            blob = dir_inline[d]
            ad_type, ad_area, info_len = 3, blob, len(blob)
        else:
            first, blob = dir_blobs[d]
            ad_type = ad_type_for(dir_mode(d))
            ad_area = long_ad_ext(ad_type, len(blob), first)
            info_len = len(blob)
        fe = build_fe(uid, 4, parent_fe, d.fe_block, info_len, ad_type, ad_area)
        blocks[d.fe_block * SECTOR:(d.fe_block + 1) * SECTOR] = fe
        uid += 1

    for f in all_files:
        mode = f.mode
        info_len = len(f.data)
        if mode == 'inline':
            ad_type, ad_area = 3, f.data
        elif mode == 'aed':
            chunks = f.chunks
            fe_ads = b''
            aed_chunks = chunks
            if chunks:
                fe_ads += _short_ad(chunks[0][1], chunks[0][0] - part_start)
                aed_chunks = chunks[1:]
            fe_ads += _short_ad(SECTOR, f.aed_block - part_start, ext_type=3)
            ad_type, ad_area = 0, fe_ads
            aed = bytearray(SECTOR)
            struct.pack_into('<I', aed, 16, 0)         # previousAllocExtLocation
            aed_ads = b''.join(_short_ad(n, b - part_start) for b, n in aed_chunks)
            struct.pack_into('<I', aed, 20, len(aed_ads))
            aed[24:24 + len(aed_ads)] = aed_ads
            _stamp_tag(aed, 0x0102, tag_version, f.aed_block - part_start,
                       crc_len=24 + len(aed_ads) - 16)
            blocks[f.aed_block * SECTOR:(f.aed_block + 1) * SECTOR] = aed
        else:
            ad_type = ad_type_for(mode)
            ad_area = b''.join(long_ad_ext(ad_type, n, b) for b, n in f.chunks)
        fe = build_fe(uid, 5, f.parent.fe_block, f.fe_block, info_len, ad_type, ad_area)
        blocks[f.fe_block * SECTOR:(f.fe_block + 1) * SECTOR] = fe
        uid += 1

    # Write file data (do this in a separate pass so chunk offsets are exact).
    for f in all_files:
        if f.mode == 'inline':
            continue
        off_in_file = 0
        for b, n in f.chunks:
            blocks[b * SECTOR:b * SECTOR + n] = f.data[off_in_file:off_in_file + n]
            off_in_file += n

    # ---- File Set Descriptor at partition block 0
    root_rel = root.fe_block - part_start
    fsd = bytearray(512)
    struct.pack_into('<H', fsd, 28, 3)                 # interchangeLevel
    struct.pack_into('<H', fsd, 30, 3)
    struct.pack_into('<I', fsd, 32, 1)                 # charSetList
    struct.pack_into('<I', fsd, 36, 1)                 # maxCharSetList
    fsd[48:112] = _charspec()
    fsd[112:240] = _dstring(volume_id, 128)
    fsd[240:304] = _charspec()
    fsd[304:336] = _dstring('MANTA_TEST', 32)
    fsd[336:368] = _dstring('', 32)
    fsd[368:400] = _dstring('', 32)
    fsd[400:416] = _long_ad(SECTOR, root_rel, 0)
    fsd[416:448] = _regid(b'*OSTA UDF Compliant', struct.pack('<H', udf_rev))
    _stamp_tag(fsd, 0x0100, tag_version, 0, crc_len=512 - 16)
    off = part_start * SECTOR
    blocks[off:off + SECTOR] = bytes(fsd) + bytes(SECTOR - len(fsd))

    # ---- Volume Descriptor Sequence: PVD, PD, LVD, TD
    if tag_version not in (2, 3):
        raise ValueError('tag_version must be 2 (UDF 1.02) or 3 (UDF 2.00+)')
    if vds_loc <= 0 or vds_loc + 4 > total_blocks:
        raise ValueError('bad VDS location')
    if reserve_vds_loc is not None and (reserve_vds_loc <= 0 or reserve_vds_loc + 4 > total_blocks):
        raise ValueError('bad reserve VDS location')

    def emit_vds(loc):
        pvd = bytearray(SECTOR)
        struct.pack_into('<I', pvd, 16, 1)
        pvd[24:56] = _dstring(volume_id, 32)
        struct.pack_into('<HHHH', pvd, 56, 1, 1, 3, 3)
        struct.pack_into('<II', pvd, 64, 1, 1)
        pvd[72:200] = _dstring('MANTA_UDF_SET', 128)
        pvd[200:264] = _charspec()
        pvd[264:328] = _charspec()
        pvd[344:376] = _regid(b'*manta test')
        pvd[388:420] = _regid(b'*manta test')
        _stamp_tag(pvd, 0x0001, tag_version, loc, crc_len=512 - 16)
        blocks[loc * SECTOR:(loc + 1) * SECTOR] = pvd

        pd = bytearray(SECTOR)
        struct.pack_into('<I', pd, 16, 1)
        struct.pack_into('<HH', pd, 20, 1, 1)              # flags, partitionNumber
        pd[24:56] = _regid(b'+NSR02')
        struct.pack_into('<I', pd, 184, 1)                 # accessType: read-only
        struct.pack_into('<II', pd, 188, part_start, part_len)
        pd[196:228] = _regid(b'*manta test')
        _stamp_tag(pd, 0x0005, tag_version, loc + 1, crc_len=512 - 16)
        blocks[(loc + 1) * SECTOR:(loc + 2) * SECTOR] = pd

        lvd = bytearray(SECTOR)
        struct.pack_into('<I', lvd, 16, 1)
        lvd[20:84] = _charspec()
        lvd[84:212] = _dstring(volume_id, 128)
        struct.pack_into('<I', lvd, 212, SECTOR)
        lvd[216:248] = _regid(b'*OSTA UDF Compliant', struct.pack('<H', udf_rev))
        lvd[248:264] = _long_ad(SECTOR, 0, 0)              # File Set Descriptor
        struct.pack_into('<II', lvd, 264, 6, 1)            # mapTableLength, numPartitionMaps
        lvd[272:304] = _regid(b'*manta test')
        struct.pack_into('<BBHH', lvd, 440, 1, 6, 1, 1)    # Type 1 map -> partition 1
        _stamp_tag(lvd, 0x0006, tag_version, loc + 2, crc_len=446 - 16)
        blocks[(loc + 2) * SECTOR:(loc + 3) * SECTOR] = lvd

        td = bytearray(16)
        _stamp_tag(td, 0x0008, tag_version, loc + 3, crc_len=0)
        off = (loc + 3) * SECTOR
        blocks[off:off + 16] = td

    emit_vds(vds_loc)
    if reserve_vds_loc is not None:
        emit_vds(reserve_vds_loc)

    # ---- Anchor Volume Descriptor Pointer(s)
    anchors = []
    if anchor == 'main':
        anchors = [256]
    elif anchor == 'reserve256':
        anchors = [total_blocks - 256]
    elif anchor == 'reserve_last':
        anchors = [total_blocks - 1]
    elif anchor == 'all':
        anchors = [256, total_blocks - 256, total_blocks - 1]
    else:
        raise ValueError('bad anchor mode')
    for ab in anchors:
        if ab <= 0 or ab >= total_blocks:
            raise ValueError('anchor block outside image')
        a = bytearray(512)
        struct.pack_into('<II', a, 16, 4 * SECTOR, vds_loc)  # main VDS extent
        if reserve_vds_loc is not None:
            struct.pack_into('<II', a, 24, 4 * SECTOR, reserve_vds_loc)  # reserve VDS extent
        _stamp_tag(a, 0x0002, tag_version, ab, crc_len=512 - 16)
        blocks[ab * SECTOR:ab * SECTOR + 512] = a


def build_udf(files, *, total_blocks=700, raw_mode=None, **opts):
    blocks = bytearray(total_blocks * SECTOR)
    write_udf(blocks, files, **opts)
    image = bytes(blocks)
    if raw_mode is not None:
        image = wrap_raw2352(image, raw_mode)
    return image
