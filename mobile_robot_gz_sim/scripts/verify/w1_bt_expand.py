import sys, xml.etree.ElementTree as ET, collections
f=sys.argv[1]; watch=set(sys.argv[2].split(',')) if len(sys.argv)>2 else set()
root=ET.parse(f).getroot()
trees={bt.get('ID'):bt for bt in root.findall('BehaviorTree')}
main=root.get('main_tree_to_execute')
cnt=collections.Counter(); used=collections.Counter(); inst=collections.defaultdict(list)
def walk(el,path):
    for ch in el:
        if ch.tag=='SubTree':
            used[ch.get('ID')]+=1
            walk(trees[ch.get('ID')], path+'/'+(ch.get('name') or ch.get('ID')))
        else:
            cnt[ch.tag]+=1
            if ch.tag in watch: inst[ch.tag].append((path, dict(ch.attrib)))
            walk(ch,path)
walk(trees[main],main)
print('trees defined:',list(trees)); print('subtree use counts:',dict(used))
print('unreferenced:',[t for t in trees if t!=main and t not in used])
for k,v in cnt.most_common(): print(v,k)
for k,l in inst.items():
    print('==',k,len(l))
    for p,a in l: print('  ',p,a)
