#!/bin/bash
# Download the authors' point-cloud maps (Google Drive links of the README, no account needed).
# Usage: docker/fetch_maps.sh <folder>      needs: pip install gdown
# The two .dae meshes of the README are only drawn by rviz and are not needed headless.
set -eu
mkdir -p "$1"
cd "$1"
for id in 1NmSnhFpppiwsUXZJgvqnwSe8FTANRkW3 1e_D1Q8BDsXBCWKjG14l7jcCbgHtyIzFV; do
    for _ in 1 2 3 4 5; do
        gdown -c "$id" && break
        sleep 5
    done
done
chmod a+r Factory.pcd Ice.pcd   # gdown writes them for the owner only, the container user is another one
ls -l Factory.pcd Ice.pcd
