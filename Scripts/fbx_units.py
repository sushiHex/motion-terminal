"""Rewrite a binary FBX's declared unit, nothing else: the fault fixture the import-scale checks must catch. Stdlib.

    patched = misunit_binary_fbx(src, dst, 100.0)     # [(property, was, now)]; dst claims metres, numbers unchanged
"""
import struct


def misunit_binary_fbx(src, dst, declared_cm_per_unit):
    """Rewrite ONLY the two GlobalSettings unit properties of a binary FBX. Geometry, skeleton and
    every node transform are copied byte-for-byte — the file's numbers stay centimetres while its
    header claims otherwise, which is the mis-unit the import-scale guard exists to catch.

    Binary FBX property layout for a P70 entry:
        S"UnitScaleFactor" S"double" S"Number" S"" D<8-byte little-endian double>
    Each S is [4-byte length][bytes]; D is the ascii byte 'D' then the double.
    """
    with open(src, 'rb') as fh:
        data = bytearray(fh.read())
    patched = []
    for name in (b'UnitScaleFactor', b'OriginalUnitScaleFactor'):
        key = struct.pack('<I', len(name)) + name
        at = data.find(key)
        if at < 0:
            raise RuntimeError('no %s property found in %s' % (name.decode(), src))
        cur = at + len(key)
        for tag in (b'double', b'Number', b''):
            expect = b'S' + struct.pack('<I', len(tag)) + tag
            if bytes(data[cur:cur + len(expect)]) != expect:
                raise RuntimeError('unexpected FBX property layout after %s' % name.decode())
            cur += len(expect)
        if data[cur:cur + 1] != b'D':
            raise RuntimeError('expected a double value for %s' % name.decode())
        was = struct.unpack('<d', bytes(data[cur + 1:cur + 9]))[0]
        data[cur + 1:cur + 9] = struct.pack('<d', float(declared_cm_per_unit))
        patched.append((name.decode(), was, float(declared_cm_per_unit)))
    with open(dst, 'wb') as fh:
        fh.write(bytes(data))
    return patched
