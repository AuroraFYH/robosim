from site_geometry import parts, add, Path, sys
add('floor', (0, 0, -.1), (18, 10, .2), None)
add('path', (0, 0, -.05), (18, 3, .1), 'Road', False)
for side in (-1, 1):
    add(f'lawn{side}', (0, side*3.25, -.05), (18, 3.5, .1), 'Grass', False)
    add(f'end{side}', (side*8.95, 0, 1), (.1, 10, 2), 'Bricks')
    add(f'wall{side}', (0, side*4.95, 1), (18, .1, 2), 'WoodFloor')
    for i in range(-6, 7):
        add(f'metre{side}_{i}', (i, side*1.32, .002), (.09, .28, .004),
            'Yellow' if i % 3 == 0 else 'White', False)

# Checkerboard faces -X. Front surface x=7, with 10 cm squares.
add('board', (7.055, 0, .8), (.09, 1.4, 1.6), 'Wood', False)
add('board_contact', (7.05, 0, .8), (.1, 1.4, 1.6), None)
for row in range(8):
    for col in range(12):
        add(f'square{row}_{col}', (7.005, .55-col*.1, .45+row*.1),
            (.01, .1, .1), 'Black' if (row+col)%2 else 'White', False)

for i, (x, y, h) in enumerate([(-7, 3, 2.5), (-3, -3, 2.1), (1, 3.6, 2.8), (7.7, -3.6, 2.4)]):
    add(f'trunk{i}', (x, y, h/2), (.16, h), 'Wood')
    add(f'crown{i}', (x, y, h+.4), (.92,), 'Grass', False)
for i, (x, y) in enumerate([(-4, 2.7), (3, -2.6)]):
    add(f'seat{i}', (x, y, .43), (1.8, .55, .1), 'Wood')
    add(f'back{i}', (x, y*1.09, .78), (1.8, .08, .65), 'Wood')
    for side in (-1, 1):
        add(f'leg{i}_{side}', (x+side*.65, y, .19), (.1, .46, .38), 'Grey')
for i, (x, y, h, color) in enumerate([(-6,-2,.4,'Orange'), (-1,2,.8,'Blue'), (0,-2,1.2,'Red')]):
    add(f'post{i}', (x, y, h/2), (.4, .4, h), color)
parts.append('</link></model></world></sdf>')
Path(sys.argv[1]).write_text('\n'.join(parts))
