#!/usr/bin/env node
'use strict';

// Runs a fixed, seeded set of route/table/nearest requests through a node_osrm
// binding and writes one canonical JSON line per request, so that the output
// of two builds of the binding (for example for two Node.js ABIs) can be
// compared byte by byte.
//
//   node_binding_requests.js run --binding <dir with node_osrm.node> \
//       --data <path/to/name.osrm> --output <file.jsonl> \
//       (--poly <name.poly> | --bbox <minLon,minLat,maxLon,maxLat>) \
//       [--algorithm CH|MLD] [--seed <int>] [--scale <float>]
//   node_binding_requests.js compare <a.jsonl> <b.jsonl>
//
// `compare` exits with 1 and lists the differing requests and fields when the
// two files are not identical.

const fs = require('fs');
const path = require('path');

const DEFAULT_SEED = 52710;
const BEARING_RANGE = 135;
const MAX_REPORTED_DIFFERENCES = 60;

function parseArguments(argv) {
    const result = {_: []};
    for (let i = 0; i < argv.length; ++i) {
        if (argv[i].startsWith('--')) {
            result[argv[i].slice(2)] = argv[++i];
        } else {
            result._.push(argv[i]);
        }
    }
    return result;
}

// mulberry32: small deterministic PRNG, identical on every Node.js version.
function createRandom(seed) {
    let state = seed >>> 0;
    return function() {
        state = (state + 0x6D2B79F5) >>> 0;
        let t = state;
        t = Math.imul(t ^ (t >>> 15), t | 1);
        t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
        return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
}

// Bounding box of an Osmosis .poly file: [minLon, minLat, maxLon, maxLat].
function readBoundingBox(polyPath) {
    const box = [Infinity, Infinity, -Infinity, -Infinity];
    fs.readFileSync(polyPath, 'utf8').split('\n').forEach(function(line) {
        const match = line.trim().match(/^(-?[0-9.]+E[+-]?[0-9]+|-?[0-9.]+)\s+(-?[0-9.]+E[+-]?[0-9]+|-?[0-9.]+)$/i);
        if (!match) return;
        const lon = Number(match[1]);
        const lat = Number(match[2]);
        box[0] = Math.min(box[0], lon);
        box[1] = Math.min(box[1], lat);
        box[2] = Math.max(box[2], lon);
        box[3] = Math.max(box[3], lat);
    });
    if (!box.every(Number.isFinite)) {
        throw new Error('No coordinates found in ' + polyPath);
    }
    return box;
}

function buildRequests(box, seed, scale) {
    const random = createRandom(seed);
    const requests = [];

    function integer(min, max) {
        return min + Math.floor(random() * (max - min + 1));
    }
    function pick(values) {
        return values[integer(0, values.length - 1)];
    }
    function coordinate() {
        const lon = box[0] + random() * (box[2] - box[0]);
        const lat = box[1] + random() * (box[3] - box[1]);
        return [Number(lon.toFixed(6)), Number(lat.toFixed(6))];
    }
    function coordinates(count) {
        const result = [];
        for (let i = 0; i < count; ++i) result.push(coordinate());
        return result;
    }
    function bearings(count) {
        const result = [];
        for (let i = 0; i < count; ++i) {
            result.push(random() < 0.2 ? null : [integer(0, 359), BEARING_RANGE]);
        }
        return result;
    }
    function range(start, count) {
        const result = [];
        for (let i = 0; i < count; ++i) result.push(start + i);
        return result;
    }
    function add(group, method, count, build) {
        const total = Math.max(1, Math.round(count * scale));
        for (let i = 0; i < total; ++i) {
            requests.push({id: group + '-' + String(i).padStart(4, '0'), group: group, method: method, options: build(i)});
        }
    }
    function addFixed(group, method, list) {
        list.forEach(function(options, i) {
            requests.push({id: group + '-' + String(i).padStart(4, '0'), group: group, method: method, options: options});
        });
    }

    // Full route geometry between a handful of stops.
    add('route-geometry', 'route', 400, function() {
        return {coordinates: coordinates(integer(2, 6)), geometries: 'geojson', overview: 'full', continue_straight: true};
    });
    // The same with a heading per stop (side of the road), some stops without.
    add('route-bearings', 'route', 400, function() {
        const points = coordinates(integer(2, 6));
        return {coordinates: points, geometries: 'geojson', overview: 'full', continue_straight: true, bearings: bearings(points.length)};
    });
    // U-turns at stops allowed.
    add('route-uturns', 'route', 200, function() {
        return {coordinates: coordinates(integer(2, 6)), geometries: 'geojson', overview: 'full', continue_straight: false};
    });
    // Costs only, no geometry.
    add('route-costs', 'route', 300, function() {
        const points = coordinates(integer(2, 8));
        const options = {coordinates: points, geometries: 'geojson', overview: 'false', continue_straight: true};
        if (random() < 0.5) options.bearings = bearings(points.length);
        return options;
    });
    // Turn-by-turn: steps and annotations, every geometry encoding, via points.
    add('route-steps', 'route', 400, function() {
        const points = coordinates(integer(2, 5));
        const options = {
            coordinates: points,
            geometries: pick(['polyline', 'polyline6', 'geojson']),
            overview: 'full',
            continue_straight: random() < 0.5,
            annotations: true,
            steps: true
        };
        if (random() < 0.5) options.bearings = bearings(points.length);
        if (points.length > 2 && random() < 0.5) options.waypoints = [0, points.length - 1];
        return options;
    });
    // Snapping limited to a few metres: many of these fail with NoSegment, and
    // the ones that snap to a small disconnected component fail with NoRoute.
    add('route-radiuses', 'route', 300, function() {
        const points = coordinates(2);
        return {
            coordinates: points,
            geometries: 'geojson',
            overview: 'full',
            continue_straight: true,
            radiuses: [integer(5, 60), integer(5, 60)]
        };
    });
    // Tight headings without a fallback: exercises NoSegment/NoRoute as well.
    add('route-tight-bearings', 'route', 200, function() {
        const points = coordinates(2);
        return {
            coordinates: points,
            geometries: 'geojson',
            overview: 'false',
            continue_straight: true,
            bearings: [[integer(0, 359), 10], [integer(0, 359), 10]]
        };
    });

    add('table', 'table', 300, function() {
        const sources = integer(1, 8);
        const destinations = integer(1, 8);
        return {
            annotations: ['distance', 'duration'],
            coordinates: coordinates(sources + destinations),
            sources: range(0, sources),
            destinations: range(sources, destinations)
        };
    });
    add('table-bearings', 'table', 300, function() {
        const sources = integer(1, 8);
        const destinations = integer(1, 8);
        return {
            annotations: ['distance', 'duration'],
            coordinates: coordinates(sources + destinations),
            sources: range(0, sources),
            destinations: range(sources, destinations),
            bearings: bearings(sources + destinations)
        };
    });
    add('table-large', 'table', 20, function() {
        const sources = integer(20, 40);
        const destinations = integer(20, 40);
        return {
            annotations: ['distance', 'duration'],
            coordinates: coordinates(sources + destinations),
            sources: range(0, sources),
            destinations: range(sources, destinations)
        };
    });

    add('nearest', 'nearest', 600, function() {
        return {coordinates: [coordinate()]};
    });

    // Edge and error cases. Coordinates far outside the data still snap to the
    // nearest road unless a radius is given.
    const inside = coordinates(4);
    const far = [[box[0] - 3, box[1] - 3], [box[2] + 5, box[3] + 5], [0, 0], [-122.4194, 37.7749]];
    addFixed('edge-route', 'route', [
        {coordinates: [inside[0], inside[0]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [inside[0]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [far[0], far[1]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [inside[1], far[2]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [far[0], far[1]], geometries: 'geojson', overview: 'full', continue_straight: true, radiuses: [100, 100]},
        {coordinates: [inside[1], far[3]], geometries: 'geojson', overview: 'false', continue_straight: true, radiuses: [null, 50]},
        {coordinates: [inside[1], far[3]], geometries: 'geojson', overview: 'false', continue_straight: true, bearings: [[90, BEARING_RANGE], [270, BEARING_RANGE]]},
        {coordinates: [inside[2], [200, 43.7]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [inside[2], [7.42, 95]], geometries: 'geojson', overview: 'full', continue_straight: true},
        {coordinates: [inside[2], inside[3]], geometries: 'geojson', overview: 'full', continue_straight: true, bearings: [[90, BEARING_RANGE]]},
        {coordinates: [inside[2], inside[3]], geometries: 'geojson', overview: 'full', continue_straight: true, bearings: [[400, BEARING_RANGE], null]},
        {coordinates: [inside[2], inside[3]], geometries: 'wkt', overview: 'full'},
        {coordinates: [inside[2], inside[3], inside[0]], geometries: 'polyline', overview: 'full', steps: true, annotations: true, waypoints: [0, 5]},
        {}
    ]);
    addFixed('edge-table', 'table', [
        {annotations: ['distance', 'duration'], coordinates: [inside[0], inside[0]], sources: [0], destinations: [1]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], inside[1]], sources: [], destinations: [1]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], inside[1]], sources: [0], destinations: []},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], inside[1]], sources: [0], destinations: [2]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0]], sources: [0], destinations: [0]},
        {annotations: ['distance', 'duration'], coordinates: [far[0], far[1], inside[2]], sources: [0], destinations: [1, 2]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], far[3]], sources: [0], destinations: [1], radiuses: [50, 50]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], [7.42, -95]], sources: [0], destinations: [1]},
        {annotations: ['distance', 'duration'], coordinates: [inside[0], inside[1]], sources: [0], destinations: [1], bearings: [[10, 5], [190, 5]]},
        {annotations: ['duration'], coordinates: [inside[0], inside[1], inside[2]]}
    ]);
    addFixed('edge-nearest', 'nearest', [
        {coordinates: [far[0]]},
        {coordinates: [far[2]]},
        {coordinates: [far[3]]},
        {coordinates: [far[3]], radiuses: [100]},
        {coordinates: [[200, 43.7]]},
        {coordinates: []},
        {coordinates: [inside[0], inside[1]]},
        {coordinates: [inside[0]], number: 3},
        {coordinates: [inside[0]], bearings: [[45, 20]]}
    ]);

    return requests;
}

// JSON with object keys in sorted order; `undefined` (not valid JSON) as null.
function canonicalize(value) {
    if (Array.isArray(value)) return value.map(canonicalize);
    if (Buffer.isBuffer(value)) return {base64: value.toString('base64')};
    if (value !== null && typeof value === 'object') {
        const result = {};
        Object.keys(value).sort().forEach(function(key) {
            result[key] = canonicalize(value[key]);
        });
        return result;
    }
    return value === undefined ? null : value;
}

function call(osrm, request) {
    return new Promise(function(resolve) {
        try {
            osrm[request.method](request.options, function(error, result) {
                if (error) {
                    resolve({error: String(error.message)});
                } else {
                    resolve({result: result});
                }
            });
        } catch (error) {
            // Invalid options are reported by throwing synchronously.
            resolve({thrown: String(error.message)});
        }
    });
}

function outcomeOf(response) {
    if (response.thrown !== undefined) return 'thrown';
    if (response.error !== undefined) return 'error ' + response.error;
    return 'ok';
}

async function run(args) {
    ['binding', 'data', 'output'].forEach(function(name) {
        if (!args[name]) throw new Error('Missing --' + name);
    });
    if (!args.poly && !args.bbox) throw new Error('Missing --poly or --bbox');
    const box = args.bbox ? args.bbox.split(',').map(Number) : readBoundingBox(args.poly);
    if (box.length !== 4 || !box.every(Number.isFinite)) throw new Error('Invalid bounding box');
    const algorithm = args.algorithm || 'CH';
    const seed = args.seed === undefined ? DEFAULT_SEED : Number(args.seed);
    const scale = args.scale === undefined ? 1 : Number(args.scale);

    const OSRM = require(path.resolve(args.binding, 'node_osrm.node')).OSRM;
    // The default algorithm is CH; construct it from the bare path, the
    // simplest and most common way to open a dataset.
    const osrm = algorithm === 'CH' ? new OSRM(path.resolve(args.data)) : new OSRM({path: path.resolve(args.data), algorithm: algorithm});

    const requests = buildRequests(box, seed, scale);
    const output = fs.openSync(args.output, 'w');
    const summary = {};
    for (const request of requests) {
        const response = await call(osrm, request);
        const line = canonicalize({id: request.id, method: request.method, options: request.options, response: response});
        fs.writeSync(output, JSON.stringify(line) + '\n');
        summary[request.group] = summary[request.group] || {};
        const outcome = outcomeOf(response);
        summary[request.group][outcome] = (summary[request.group][outcome] || 0) + 1;
    }
    fs.closeSync(output);

    console.log('node ' + process.version + ' (node-v' + process.versions.modules + '), algorithm ' + algorithm +
                ', seed ' + seed + ', ' + requests.length + ' requests -> ' + args.output);
    Object.keys(summary).forEach(function(group) {
        const outcomes = Object.keys(summary[group]).sort().map(function(outcome) {
            return outcome + ': ' + summary[group][outcome];
        });
        console.log('  ' + group.padEnd(22) + outcomes.join(', '));
    });
}

function collectDifferences(a, b, where, differences) {
    if (a === b) return;
    const bothObjects = a !== null && b !== null && typeof a === 'object' && typeof b === 'object' &&
                        Array.isArray(a) === Array.isArray(b);
    if (!bothObjects) {
        let magnitude = '';
        if (typeof a === 'number' && typeof b === 'number') {
            const absolute = Math.abs(a - b);
            const relative = absolute / Math.max(Math.abs(a), Math.abs(b));
            magnitude = ' (absolute ' + absolute + ', relative ' + relative + ')';
        }
        differences.push(where + ': ' + JSON.stringify(a) + ' != ' + JSON.stringify(b) + magnitude);
        return;
    }
    if (Array.isArray(a) && a.length !== b.length) {
        differences.push(where + ': array length ' + a.length + ' != ' + b.length);
    }
    const keys = Array.from(new Set(Object.keys(a).concat(Object.keys(b))));
    keys.forEach(function(key) {
        if (!(key in a)) {
            differences.push(where + '.' + key + ': only in second');
        } else if (!(key in b)) {
            differences.push(where + '.' + key + ': only in first');
        } else {
            collectDifferences(a[key], b[key], where + '.' + key, differences);
        }
    });
}

function compare(args) {
    if (args._.length !== 2) throw new Error('compare needs two files');
    const first = fs.readFileSync(args._[0], 'utf8').split('\n').filter(Boolean);
    const second = fs.readFileSync(args._[1], 'utf8').split('\n').filter(Boolean);
    let differing = 0;
    let reported = 0;
    if (first.length !== second.length) {
        console.log('Number of requests differs: ' + first.length + ' != ' + second.length);
        differing += 1;
    }
    for (let i = 0; i < Math.min(first.length, second.length); ++i) {
        if (first[i] === second[i]) continue;
        differing += 1;
        const a = JSON.parse(first[i]);
        const b = JSON.parse(second[i]);
        const differences = [];
        collectDifferences(a, b, a.id, differences);
        differences.forEach(function(difference) {
            if (reported++ < MAX_REPORTED_DIFFERENCES) console.log(difference);
        });
    }
    if (reported > MAX_REPORTED_DIFFERENCES) {
        console.log('... and ' + (reported - MAX_REPORTED_DIFFERENCES) + ' more differing fields');
    }
    console.log(first.length + ' and ' + second.length + ' requests, ' + differing + ' differ: ' +
                args._[0] + ' vs ' + args._[1]);
    if (differing > 0) process.exit(1);
}

async function main() {
    const command = process.argv[2];
    const args = parseArguments(process.argv.slice(3));
    if (command === 'run') {
        await run(args);
    } else if (command === 'compare') {
        compare(args);
    } else {
        throw new Error('Usage: node_binding_requests.js run|compare ...');
    }
}

main().catch(function(error) {
    console.error(error.stack || String(error));
    process.exit(2);
});
