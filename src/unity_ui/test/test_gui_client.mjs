// Pure client tests. No browser, HTTP request, ROS connection or timer runs.
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';

const source = readFileSync(new URL('../config/gui_client.js', import.meta.url));
const client = await import(`data:text/javascript;base64,${source.toString('base64')}`);

test('saved history cannot be reported as live readiness', async () => {
  const previous = globalThis.fetch;
  globalThis.fetch = async () => ({ ok: true, json: async () => ({
    loaded: true, complete: false, issues: ['MISSING_IMAGE'], latest: {},
  }) });
  try {
    const result = await client.loadHistory();
    assert.equal(result.live, false);
    assert.equal(result.complete, false);
    assert.equal(result.source, 'saved_history');
  } finally { globalThis.fetch = previous; }
});

test('subscriptions expose no command publisher and clean up', () => {
  const topics = [];
  const handlers = new Map();
  const updates = [];
  class Topic {
    constructor(config) { Object.assign(this, config); topics.push(this); }
    subscribe(callback) { this.callback = callback; }
    unsubscribe() { this.removed = true; }
  }
  const ros = {
    on: (name, fn) => handlers.set(name, fn),
    off: name => handlers.delete(name),
  };
  const cleanup = client.subscribeMonitoring({ Topic }, ros, value => updates.push(value));
  assert.equal(topics.length, 6);
  assert.ok(topics.every(topic => !topic.name.includes('cmd_vel')));
  topics[0].callback({ ready: true });
  assert.equal(updates[0].live, true);
  handlers.get('close')();
  assert.equal(updates[1].live, false);
  cleanup();
  assert.ok(topics.every(topic => topic.removed));
  assert.equal(handlers.size, 0);
});

test('image query is encoded and invalid heartbeat intervals rejected', () => {
  assert.equal(client.imageUrl('a&b.jpg'), '/api/image?path=a%26b.jpg');
  assert.throws(() => client.startAdminHeartbeat({}, {}, 0));
  assert.throws(() => client.startAdminHeartbeat({}, {}, Number.NaN));
});
