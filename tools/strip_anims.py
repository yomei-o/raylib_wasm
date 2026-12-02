"""glb からアニメーションを取り除いて、使われなくなったバイナリも詰める

usage: python tools/strip_anims.py <file.glb> [...]   （上書き）

歩行者モデルは骨格が共通なので、アニメーションは 1 体分（character-male-a）だけ残して
ほかのモデルからは削り、docs/assets.data を小さくする。
"""
import json
import struct
import sys


def main():
    for path in sys.argv[1:]:
        b = open(path, 'rb').read()
        jlen = struct.unpack('<I', b[12:16])[0]
        j = json.loads(b[20:20 + jlen])
        off = 20 + jlen
        blen = struct.unpack('<I', b[off:off + 4])[0]
        bin_ = b[off + 8:off + 8 + blen]
        before = len(b)
        j.pop('animations', None)

        # まだ使われている accessor / bufferView を集める
        used_acc = set()
        for m in j.get('meshes', []):
            for p in m['primitives']:
                used_acc.update(p['attributes'].values())
                if 'indices' in p:
                    used_acc.add(p['indices'])
                for t in p.get('targets', []):
                    used_acc.update(t.values())
        for s in j.get('skins', []):
            if 'inverseBindMatrices' in s:
                used_acc.add(s['inverseBindMatrices'])
        used_bv = {j['accessors'][a]['bufferView'] for a in used_acc if 'bufferView' in j['accessors'][a]}
        used_bv.update(img['bufferView'] for img in j.get('images', []) if 'bufferView' in img)

        # 番号を振り直してバイナリを詰める
        acc_map, new_acc = {}, []
        for i, a in enumerate(j['accessors']):
            if i in used_acc:
                acc_map[i] = len(new_acc)
                new_acc.append(a)
        bv_map, new_bv, out = {}, [], bytearray()
        for i, v in enumerate(j['bufferViews']):
            if i not in used_bv:
                continue
            while len(out) % 4:
                out.append(0)
            data = bin_[v.get('byteOffset', 0):v.get('byteOffset', 0) + v['byteLength']]
            nv = dict(v)
            nv['byteOffset'] = len(out)
            out += data
            bv_map[i] = len(new_bv)
            new_bv.append(nv)
        for a in new_acc:
            if 'bufferView' in a:
                a['bufferView'] = bv_map[a['bufferView']]
        for img in j.get('images', []):
            if 'bufferView' in img:
                img['bufferView'] = bv_map[img['bufferView']]
        for m in j.get('meshes', []):
            for p in m['primitives']:
                p['attributes'] = {k: acc_map[v] for k, v in p['attributes'].items()}
                if 'indices' in p:
                    p['indices'] = acc_map[p['indices']]
                if 'targets' in p:
                    p['targets'] = [{k: acc_map[v] for k, v in t.items()} for t in p['targets']]
        for s in j.get('skins', []):
            if 'inverseBindMatrices' in s:
                s['inverseBindMatrices'] = acc_map[s['inverseBindMatrices']]
        j['accessors'], j['bufferViews'] = new_acc, new_bv
        while len(out) % 4:
            out.append(0)
        j['buffers'] = [{'byteLength': len(out)}]

        js = json.dumps(j, separators=(',', ':')).encode()
        while len(js) % 4:
            js += b' '
        total = 12 + 8 + len(js) + 8 + len(out)
        with open(path, 'wb') as f:
            f.write(struct.pack('<III', 0x46546C67, 2, total))
            f.write(struct.pack('<II', len(js), 0x4E4F534A)); f.write(js)
            f.write(struct.pack('<II', len(out), 0x004E4942)); f.write(out)
        print(f'{path}: {before} -> {total} bytes')


if __name__ == '__main__':
    main()
