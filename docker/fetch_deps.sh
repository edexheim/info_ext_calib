#!/bin/bash
# Download the GTSAM and Pangolin source tarballs (README commits) used by the Dockerfile's "deps" build context.
set -e
OUT=${1:-deps}; mkdir -p "$OUT"
G=f6ef1d6d2cdb84286befc3ce686e32ff4d653a6b; P=bcf41ec8b2853eb132dbe5cbe65ca8eade31846e
[ -s "$OUT/gtsam-$G.tar.gz" ] || curl -fL -o "$OUT/gtsam-$G.tar.gz" https://github.com/borglab/gtsam/archive/$G.tar.gz
[ -s "$OUT/pangolin-$P.tar.gz" ] || curl -fL -o "$OUT/pangolin-$P.tar.gz" https://github.com/stevenlovegrove/Pangolin/archive/$P.tar.gz
[ -s "$OUT/eigen-3.4.0.tar.gz" ] || curl -fL -o "$OUT/eigen-3.4.0.tar.gz" https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
ls -la "$OUT"
