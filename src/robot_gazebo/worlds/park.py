"""T01 park circuit. Centreline (-9,0) -> (9,0) -> (9,12) -> (-9,12)."""
from site_geometry import parts, add, Path, sys
from random import Random

rng = Random(435)
parts[0] = parts[0].replace('name="basic"', 'name="park"').replace(
    '-12 -12 17 0 0.79 0.785398', '-15 -15 28 0 0.83 0.95')
add('ground',(0,6,-.1),(34,28,.2),None)
add('lawn',(0,6,-.051),(34,28,.1),'Grass',False)
for i,y in enumerate((0,12)):
    add(f'walk{i}', (0,y,-.05),(21,3,.1),'Road',False)
for i,x in enumerate((-9,0,9)):
    add(f'join{i}', (x,6,-.05),(3,9,.1),'Road',False)
# Kerb stones double as visual texture and identify branch points.
for row,y in enumerate((-1.52,1.52,10.48,13.52)):
    for x in range(-10,11):
        if row in [1,2] and min(abs(x-a) for a in (-9,0,9))<2:
            continue
        add(f'stone{row}_{x}',(x,y,.025),(.94,.10,.05),'Grey' if x%4 else 'White',False)
for row,x in enumerate((-10.52,-7.48,-1.52,1.52,7.48,10.52)):
    for y in range(2,11):
        add(f'side{row}_{y}',(x,y,.025),(.1,.94,.05),'Grey' if y%4 else 'White',False)

def tree(i,x,y):
    h = rng.uniform(2.3,3.8)
    add(f'bark{i}',(x,y,h/2),(.18,h),'Trunk')
    for j in range(3):
        add(f'leaves{i}_{j}',(x+rng.uniform(-.6,.6),y+rng.uniform(-.6,.6),h+.6*j),
            (rng.uniform(.9,1.6),),'Grass',False)

trees = [(x,y) for x in (-13,13) for y in range(-4,18,4)]
trees += [(x,y) for y in (-5,17) for x in range(-10,12,4)]
trees += [(-5,4),(-3,8),(3,3),(6,9),(4,8),(-6,9)]
for i,(x,y) in enumerate(trees):
    tree(i,x+rng.uniform(-.6,.6),y+rng.uniform(-.6,.6))
for i,(x,y) in enumerate([(-5,-2.45),(5,14.5),(4,2.45),(-4,9.5)]):
    side = -1 if i in [0,3] else 1
    add(f'bench{i}',(x,y,.44),(2,.52,.09),'Wood')
    for j in range(3):
        add(f'back{i}_{j}',(x,y+side*.24,.59+.15*j),(2,.08,.12),'Wood')
    for j in (-1,1):
        add(f'leg{i}_{j}',(x+j*.76,y,.21),(.09,.5,.42),'DarkGrey')
for i,(x,y) in enumerate([(-7,2),(2,-2),(11,2),(7,10),(-2,14),(-11,10)]):
    add(f'pole{i}',(x,y,.91),(.055,1.82),'DarkGrey')
    add(f'sign{i}',(x,y,1.52),(.12,.76,.53),['Orange','Blue','Red'][i%3])
    for j in range(i+1):
        add(f'code{i}_{j}',(x,y-.27+j*.106,1.52),(.13,.05,.32),'White',False)
for i,(x,y) in enumerate([(-8,-2.2),(6,-2.3),(11.5,6),(-11.5,5),(1,14.4)]):
    add(f'lamp{i}',(x,y,1.5),(.07,3),'DarkGrey')
    add(f'globe{i}',(x,y,3.1),(.24,),'WhiteGlow',False)
# A small brick shelter with an open front and a slatted pergola.
add('kiosk',(-3,15.5,1.45),(5,2.4,2.9),'Bricks')
add('roof',(-3,15.5,3),(5.6,3,.18),'DarkGrey')
for i,x in enumerate((-4.5,-2.9,-1.4)):
    add(f'window{i}',(x,14.28,1.4),(1.1,.06,1.15),'WoodPallet',False)
for x in (3,6):
    for y in (4,6):
        add(f'pillar{x}_{y}',(x,y,1.3),(.16,.16,2.6),'Wood')
for i in range(9):
    add(f'beam{i}',(2.7+i*.45,5,2.65),(.2,2.8,.2),'Wood',False)
for i in range(4):
    x,y = [(-4,5.8),(5,8.4),(7,-3.4),(-8,15)][i]
    add(f'planter{i}',(x,y,.21),(2.6,1,.42),'Bricks')
    for j in range(8):
        add(f'shrub{i}_{j}',(x-1+j*.28,y+rng.uniform(-.25,.25),.58),
            (rng.uniform(.24,.41),),'Grass',False)
# Perimeter keeps manual runs inside the floor.
for s in (-1,1):
    add(f'fenceX{s}',(s*16.92,6,.55),(.16,28,1.1),'Wood')
    add(f'fenceY{s}',(0,6+s*13.92,.55),(34,.16,1.1),'Bricks')
parts.append('</link></model></world></sdf>')
Path(sys.argv[1]).write_text('\n'.join(parts))
