/**
 * HTTP client for the Master ESP32 API Server (http://192.168.4.1),
 * plus a built-in in-browser Mock ESP32 backend for hardware-free testing.
 */
export class Esp32Client {
  constructor() {
    this.baseUrl = 'http://192.168.4.1';
    this.mode = 'esp32'; // 'esp32' | 'mock'
    this.lease = 0;
    this.seq = 0;
    this.armed = false;
    this.driveInFlight = false;
    this.pendingDrive = null;

    // In-browser mock dual-ESP32 state
    this.mock = {
      armed: false,
      lease: 0,
      maxPwm: 140,
      faults: 0,
      v: 0,
      w: 0,
      leftPwm: 0,
      rightPwm: 0,
      leftEnc0: 0,
      leftEnc1: 0,
      rightEnc0: 0,
      rightEnc1: 0,
      lastCmdMs: 0,
      startMs: performance.now(),
    };
  }

  configure(baseUrl, mode) {
    this.baseUrl = (baseUrl || 'http://192.168.4.1').replace(/\/+$/, '');
    this.mode = mode === 'mock' ? 'mock' : 'esp32';
  }

  async health() {
    if (this.mode === 'mock') {
      return {
        ok: true,
        role: 'master-mock',
        side: 'L',
        armed: this.mock.armed,
        slave_online: true,
        uptime_ms: Math.round(performance.now() - this.mock.startMs),
      };
    }
    const res = await fetchWithTimeout(`${this.baseUrl}/api/health`, { method: 'GET' }, 1500);
    return res.json();
  }

  async status() {
    if (this.mode === 'mock') {
      const now = performance.now();
      if (this.mock.armed && now - this.mock.lastCmdMs > 300) {
        this.mock.armed = false;
        this.mock.leftPwm = 0;
        this.mock.rightPwm = 0;
        this.mock.v = 0;
        this.mock.w = 0;
        this.mock.faults |= 1;
        this.armed = false;
        this.lease = 0;
      }
      return {
        ok: true,
        role: 'master-mock',
        master_side: 'L',
        armed: this.mock.armed,
        lease: this.mock.lease,
        faults: this.mock.faults,
        max_pwm: this.mock.maxPwm,
        uptime_ms: Math.round(now - this.mock.startMs),
        slave_online: true,
        slave_armed: this.mock.armed,
        slave_age_ms: 12,
        slave_ip: '192.168.4.2',
        cmd: { v: this.mock.v, w: this.mock.w, seq: this.seq },
        left: {
          m1_pwm: this.mock.leftPwm,
          m2_pwm: this.mock.leftPwm,
          c0: Math.round(this.mock.leftEnc0),
          c1: Math.round(this.mock.leftEnc1),
          err0: 0,
          err1: 0,
        },
        right: {
          m1_pwm: this.mock.rightPwm,
          m2_pwm: this.mock.rightPwm,
          c0: Math.round(this.mock.rightEnc0),
          c1: Math.round(this.mock.rightEnc1),
          err0: 0,
          err1: 0,
        },
      };
    }
    const res = await fetchWithTimeout(`${this.baseUrl}/api/status`, { method: 'GET' }, 1500);
    return res.json();
  }

  async arm() {
    if (this.mode === 'mock') {
      const lease = Math.floor(Math.random() * 900000) + 100000;
      this.mock.armed = true;
      this.mock.lease = lease;
      this.mock.faults = 0;
      this.mock.lastCmdMs = performance.now();
      this.lease = lease;
      this.seq = 0;
      this.armed = true;
      return { ok: true, lease, max_pwm: this.mock.maxPwm, slave_online: true };
    }
    const res = await fetchWithTimeout(`${this.baseUrl}/api/arm`, { method: 'POST' }, 2000);
    const data = await res.json();
    if (!res.ok || !data.ok) {
      throw new Error(data.error || `HTTP ${res.status}`);
    }
    this.lease = Number(data.lease);
    this.seq = 0;
    this.armed = true;
    return data;
  }

  async drive(v, w, meta = null) {
    if (!this.armed || !this.lease) return null;
    if (this.mode === 'mock') {
      this.seq++;
      let lp = 0;
      let rp = 0;
      const side = meta && meta.side ? meta.side : 'both';
      if (side === 'left') {
        lp = Math.max(-this.mock.maxPwm, Math.min(this.mock.maxPwm, Math.round(v * this.mock.maxPwm)));
      } else if (side === 'right') {
        rp = Math.max(-this.mock.maxPwm, Math.min(this.mock.maxPwm, Math.round(v * this.mock.maxPwm)));
      } else {
        [lp, rp] = mixDifferential(v, w, this.mock.maxPwm);
      }
      this.mock.v = v;
      this.mock.w = w;
      this.mock.leftPwm = lp;
      this.mock.rightPwm = rp;
      this.mock.leftEnc0 += lp * 0.12;
      this.mock.leftEnc1 += lp * 0.12;
      this.mock.rightEnc0 += rp * 0.12;
      this.mock.rightEnc1 += rp * 0.12;
      this.mock.lastCmdMs = performance.now();
      return { ok: true, left_pwm: lp, right_pwm: rp, seq: this.seq, slave_online: true };
    }

    if (this.driveInFlight) {
      this.pendingDrive = { v, w, meta };
      return null;
    }

    this.driveInFlight = true;
    try {
      this.seq++;
      const params = {
        lease: String(this.lease),
        seq: String(this.seq),
        v: v.toFixed(3),
        w: w.toFixed(3),
      };
      if (meta && meta.zone) params.zone = String(meta.zone);
      if (meta && meta.cmd) params.cmd = String(meta.cmd);
      if (meta && meta.side) params.side = String(meta.side);
      const body = new URLSearchParams(params);
      const res = await fetchWithTimeout(
        `${this.baseUrl}/api/drive`,
        {
          method: 'POST',
          headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
          body: body.toString(),
        },
        600
      );
      const data = await res.json();
      if (!res.ok || !data.ok) {
        this.armed = false;
        this.lease = 0;
        throw new Error(data.error || `Drive rejected (${res.status})`);
      }
      return data;
    } finally {
      this.driveInFlight = false;
      if (this.pendingDrive && this.armed) {
        const next = this.pendingDrive;
        this.pendingDrive = null;
        this.drive(next.v, next.w, next.meta).catch(() => {});
      }
    }
  }

  async stop() {
    this.pendingDrive = null;
    this.armed = false;
    this.lease = 0;
    if (this.mode === 'mock') {
      this.mock.armed = false;
      this.mock.lease = 0;
      this.mock.v = 0;
      this.mock.w = 0;
      this.mock.leftPwm = 0;
      this.mock.rightPwm = 0;
      return { ok: true, armed: false };
    }
    try {
      const res = await fetchWithTimeout(`${this.baseUrl}/api/stop`, { method: 'POST' }, 1500);
      return await res.json();
    } catch {
      return { ok: false };
    }
  }

  async setConfig({ maxPwm, zeroEncoders } = {}) {
    if (this.mode === 'mock') {
      if (maxPwm !== undefined) {
        this.mock.maxPwm = Math.max(60, Math.min(255, Math.round(maxPwm)));
      }
      if (zeroEncoders) {
        this.mock.leftEnc0 = 0;
        this.mock.leftEnc1 = 0;
        this.mock.rightEnc0 = 0;
        this.mock.rightEnc1 = 0;
      }
      return { ok: true, max_pwm: this.mock.maxPwm };
    }
    const params = new URLSearchParams();
    if (maxPwm !== undefined) params.set('max_pwm', String(Math.round(maxPwm)));
    if (zeroEncoders) params.set('zero_encoders', '1');
    const res = await fetchWithTimeout(
      `${this.baseUrl}/api/config`,
      {
        method: 'POST',
        headers: { 'Content-Type': 'application/x-www-form-urlencoded' },
        body: params.toString(),
      },
      1500
    );
    return res.json();
  }
}

function mixDifferential(v, w, maxPwm) {
  let l = v - w;
  let r = v + w;
  const peak = Math.max(Math.abs(l), Math.abs(r));
  if (peak > 1) {
    l /= peak;
    r /= peak;
  }
  return [Math.round(l * maxPwm), Math.round(r * maxPwm)];
}

async function fetchWithTimeout(url, options, timeoutMs) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeoutMs);
  try {
    return await fetch(url, { ...options, signal: controller.signal });
  } finally {
    clearTimeout(timer);
  }
}
