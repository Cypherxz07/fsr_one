/**
 * Lightweight, zero-dependency rosbridge v2 WebSocket client.
 * Works 100% offline on local robot Wi-Fi without external CDNs.
 *
 * Protocol reference: https://github.com/RobotWebTools/rosbridge_suite
 */
(function (global) {
  'use strict';

  class RosbridgeClient {
    constructor(url, options = {}) {
      this.url = url;
      this.reconnectDelayMs = options.reconnectDelayMs || 3000;
      this.ws = null;
      this.connected = false;
      this._closedByUser = false;
      this._reconnectTimer = null;
      this._listeners = { open: [], close: [], error: [] };
      this._subscriptions = new Map(); // topic -> { type, callbacks: Set<fn> }
      this._advertised = new Map();    // topic -> type
    }

    on(event, fn) {
      if (this._listeners[event]) this._listeners[event].push(fn);
      return this;
    }

    _emit(event, arg) {
      (this._listeners[event] || []).forEach(fn => {
        try { fn(arg); } catch (err) { console.error('[Rosbridge] listener error:', err); }
      });
    }

    connect() {
      this._closedByUser = false;
      if (this._reconnectTimer) {
        clearTimeout(this._reconnectTimer);
        this._reconnectTimer = null;
      }

      try {
        this.ws = new WebSocket(this.url);
      } catch (err) {
        this._emit('error', err);
        this._scheduleReconnect();
        return;
      }

      this.ws.onopen = () => {
        this.connected = true;
        // Re-advertise and re-subscribe after reconnect
        this._advertised.forEach((type, topic) => {
          this._send({ op: 'advertise', topic, type });
        });
        this._subscriptions.forEach((entry, topic) => {
          this._send({ op: 'subscribe', topic, type: entry.type });
        });
        this._emit('open');
      };

      this.ws.onmessage = (evt) => {
        let packet;
        try {
          packet = JSON.parse(evt.data);
        } catch {
          return;
        }
        if (packet.op === 'publish' && packet.topic) {
          const entry = this._subscriptions.get(packet.topic);
          if (entry) {
            entry.callbacks.forEach(cb => {
              try { cb(packet.msg); } catch (err) { console.error('[Rosbridge] sub cb error:', err); }
            });
          }
        }
      };

      this.ws.onerror = (err) => {
        this._emit('error', err);
      };

      this.ws.onclose = () => {
        const wasConnected = this.connected;
        this.connected = false;
        this._emit('close', wasConnected);
        if (!this._closedByUser) {
          this._scheduleReconnect();
        }
      };
    }

    close() {
      this._closedByUser = true;
      if (this._reconnectTimer) clearTimeout(this._reconnectTimer);
      if (this.ws) this.ws.close();
    }

    _scheduleReconnect() {
      if (this._reconnectTimer) return;
      this._reconnectTimer = setTimeout(() => {
        this._reconnectTimer = null;
        this.connect();
      }, this.reconnectDelayMs);
    }

    _send(obj) {
      if (this.ws && this.ws.readyState === WebSocket.OPEN) {
        this.ws.send(JSON.stringify(obj));
        return true;
      }
      return false;
    }

    subscribe(topic, type, callback) {
      let entry = this._subscriptions.get(topic);
      if (!entry) {
        entry = { type, callbacks: new Set() };
        this._subscriptions.set(topic, entry);
        if (this.connected) {
          this._send({ op: 'subscribe', topic, type });
        }
      }
      entry.callbacks.add(callback);
      return () => {
        entry.callbacks.delete(callback);
        if (entry.callbacks.size === 0) {
          this._subscriptions.delete(topic);
          this._send({ op: 'unsubscribe', topic });
        }
      };
    }

    subscribeJson(topic, callback) {
      return this.subscribe(topic, 'std_msgs/msg/String', (msg) => {
        if (!msg || typeof msg.data !== 'string') return;
        try {
          callback(JSON.parse(msg.data));
        } catch (err) {
          console.warn(`[Rosbridge] Bad JSON on ${topic}:`, msg.data);
        }
      });
    }

    publish(topic, type, msg) {
      if (!this._advertised.has(topic)) {
        this._advertised.set(topic, type);
        this._send({ op: 'advertise', topic, type });
      }
      return this._send({ op: 'publish', topic, msg });
    }

    publishJson(topic, payload) {
      return this.publish(topic, 'std_msgs/msg/String', {
        data: JSON.stringify(payload),
      });
    }
  }

  /**
   * Fetch /api/config (menu + tables + rosbridge_port) with a safe fallback.
   */
  async function loadFsrConfig() {
    try {
      const res = await fetch('/api/config', { cache: 'no-store' });
      if (res.ok) return await res.json();
    } catch (err) {
      console.warn('[FSR] Failed to load /api/config, using fallback defaults.', err);
    }
    return {
      rosbridge_port: 9090,
      menu: { restaurant: { name: 'Campus Kitchen', subtitle: 'Robot Table Delivery', currency: '₦' }, categories: [], items: [] },
      tables: { tables: [{ number: 1, label: 'Table 1' }, { number: 2, label: 'Table 2' }, { number: 3, label: 'Table 3' }] },
    };
  }

  function makeRosbridgeUrl(port = 9090) {
    const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    const host = window.location.hostname || 'localhost';
    return `${proto}//${host}:${port}`;
  }

  global.RosbridgeClient = RosbridgeClient;
  global.loadFsrConfig = loadFsrConfig;
  global.makeRosbridgeUrl = makeRosbridgeUrl;
})(window);

