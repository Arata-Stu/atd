import assert from 'node:assert/strict';
import test from 'node:test';
import { cloudLayers, cloudStops, defaultCloudColors, parseCloudColors } from '../src/map_cloud_colors.ts';

const sample = { points: [[0, 1, -9], [1, 1, -1], [2, 1, 1], [3, 1, 3], [4, 1, 84]] };

test('the landmark viewer height scale is fixed in metres, including both clipped ends', () => {
  const original = structuredClone(sample);
  const layers = cloudLayers(sample, defaultCloudColors);
  assert.deepEqual(layers.map(({color, points}) => [color, points.length]),
    [['#7987ffcc', 2], ['#5cdeb1cc', 1], ['#ffad6bcc', 2]]);
  assert.deepEqual(sample, original);
  for (const profile of ['height', 'viridis', 'plasma']) {
    const settings = {...defaultCloudColors, profile};
    const palette = cloudStops(settings);
    const levels = palette.map((_, i) => [0, i, -1 + 4 * i / (palette.length - 1)]);
    assert.deepEqual(cloudLayers({points: levels}, settings).map(layer => layer.color.slice(0, 7)), palette);
  }
});

test('the custom gradient uses both selected colors and interpolates between them', () => {
  const colors = { ...defaultCloudColors, profile: 'custom', low: '#145578', high: '#f797ba' };
  assert.deepEqual(cloudLayers(sample, colors).map(layer => layer.color), ['#145578cc', '#867699cc', '#f797bacc']);
  assert.deepEqual(cloudStops(colors), [colors.low, colors.high]);
});

test('single color applies to all points, retaining the previous style outside the editor', () => {
  const colors = { ...defaultCloudColors, profile: 'solid', solid: '#785634' };
  assert.deepEqual(cloudLayers(sample, colors), [{ color: '#78563466', points: sample.points }]);
  assert.deepEqual(cloudLayers(sample), [{ color: '#718d7e66', points: sample.points }]);
});

test('empty, flat and partially missing heights do not distort the scale or hide valid points', () => {
  assert.deepEqual(cloudLayers(null, defaultCloudColors), []);
  const points = [[0, 2], [1, 1, NaN], [4, NaN, 2], [0, 1, 1], [1, 1, 1]];
  const layers = cloudLayers({points}, defaultCloudColors);
  assert.deepEqual(layers.map(layer => layer.points), [points.slice(0, 2), points.slice(3)]);
  assert.equal(layers[1].color, '#5cdeb1cc');
});

test('a large cloud uses the same sampled points in every profile', () => {
  const cloud = { points: Array.from({length: 60_001}, (_, i) => [i, 0, i % 3]) };
  const sampled = cloud.points.filter((_, i) => i % 2 === 0);
  const layers = cloudLayers(cloud, defaultCloudColors);
  assert.deepEqual(layers.flatMap(layer => layer.points).sort((a,b) => a[0] - b[0]), sampled);
  assert.deepEqual(cloudLayers(cloud)[0].points, sampled);
});

test('invalid or obsolete preferences recover without accepting arbitrary CSS', () => {
  for (const value of [null, {}, {profile: '__proto__'}, {profile: ['solid']}, {low:'url(bad)'}, {solid: '#777'}]) {
    assert.deepEqual(parseCloudColors(value), defaultCloudColors);
  }
  const valid = {...defaultCloudColors, profile: 'viridis', high: '#1234aB'};
  assert.deepEqual(parseCloudColors(valid), valid);
});
