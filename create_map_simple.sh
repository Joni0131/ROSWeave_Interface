#!/bin/bash
mkdir -p nav2_ws/maps

WIDTH=100
HEIGHT=100

# PGM Header
printf "P5\n%d %d\n255\n" $WIDTH $HEIGHT > nav2_ws/maps/map.pgm

# Generate data
for (( y=0; y<HEIGHT; y++ )); do
    for (( x=0; x<WIDTH; x++ )); do
        if [ $x -eq 0 ] || [ $x -eq $((WIDTH-1)) ] || [ $y -eq 0 ] || [ $y -eq $((HEIGHT-1)) ] || \
           { [ $x -ge 40 ] && [ $x -le 60 ] && [ $y -ge 40 ] && [ $y -le 60 ]; }; then
            printf "\xff"
        else
            printf "\x00"
        fi
    done
done >> nav2_ws/maps/map.pgm

# Create YAML
cat <<EOF > nav2_ws/maps/map.yaml
image: map.pgm
resolution: 0.05
origin: [-1.0, -1.0, 0.0]
occupied_thresh: 0.65
free_thresh: 0.196
negate: true
mode: trinary
EOF

echo "Map created successfully"
