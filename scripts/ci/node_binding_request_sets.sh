#!/bin/bash

# Runs scripts/ci/node_binding_requests.js for every dataset prepared by the
# compare-node-bindings CI job, with the node on PATH:
#
#   node_binding_request_sets.sh <binding dir> <data dir> <output prefix> [algorithms]
#
# <data dir> holds monaco/{ch,mld}/monaco.osrm, monaco.poly and
# islands/{ch,mld}/islands.osrm (two roads that are not connected, see
# test/data/islands.osm), so that requests without a route are covered too.

set -eu
set -o pipefail

BINDING=$1
DATA=$2
OUTPUT_PREFIX=$3
ALGORITHMS=${4:-CH MLD}
SCRIPT="$(dirname "$0")/node_binding_requests.js"

for ALGORITHM in ${ALGORITHMS}; do
    DIR=$(echo "${ALGORITHM}" | tr '[:upper:]' '[:lower:]')
    node "${SCRIPT}" run --binding "${BINDING}" --algorithm "${ALGORITHM}" \
         --data "${DATA}/monaco/${DIR}/monaco.osrm" --poly "${DATA}/monaco.poly" \
         --output "${OUTPUT_PREFIX}-monaco-${DIR}.jsonl"
    node "${SCRIPT}" run --binding "${BINDING}" --algorithm "${ALGORITHM}" \
         --data "${DATA}/islands/${DIR}/islands.osrm" --bbox 7.409,43.729,7.421,43.741 --scale 0.1 \
         --output "${OUTPUT_PREFIX}-islands-${DIR}.jsonl"
done
