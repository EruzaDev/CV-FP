/**
 * Offline pure-JS MobileNetV3-Small (fused Conv+BN) inference engine
 * for ParkPilot (CV-FP) 9-zone autonomous parking.
 *
 * Zero external runtime dependencies — runs 100% offline in modern browsers
 * and Capacitor Android WebViews.
 */

function float16ToFloat32(h) {
  const s = (h & 0x8000) >> 15;
  const e = (h & 0x7c00) >> 10;
  const f = h & 0x03ff;
  if (e === 0) {
    return (s ? -1 : 1) * Math.pow(2, -14) * (f / 1024);
  }
  if (e === 0x1f) {
    return f ? NaN : (s ? -Infinity : Infinity);
  }
  return (s ? -1 : 1) * Math.pow(2, e - 15) * (1 + f / 1024);
}

function decodeTensor(buffer, desc) {
  const u16 = new Uint16Array(buffer, desc.offset, desc.length);
  const out = new Float32Array(desc.length);
  for (let i = 0; i < desc.length; i++) {
    out[i] = float16ToFloat32(u16[i]);
  }
  return out;
}

function applyAct(val, act) {
  if (act === 'relu') return val > 0 ? val : 0;
  if (act === 'hardswish') {
    const t = val + 3;
    if (t <= 0) return 0;
    if (t >= 6) return val;
    return val * (t / 6);
  }
  if (act === 'hardsigmoid') {
    const t = val + 3;
    if (t <= 0) return 0;
    if (t >= 6) return 1;
    return t / 6;
  }
  return val;
}

function runConv2d(input, inH, inW, layer) {
  const { in_c: inC, out_c: outC, k, stride, pad, groups, act, w, b } = layer;
  const outH = Math.floor((inH + 2 * pad - k) / stride) + 1;
  const outW = Math.floor((inW + 2 * pad - k) / stride) + 1;
  const outHW = outH * outW;
  const inHW = inH * inW;
  const out = new Float32Array(outC * outHW);

  // Fast path 1: 1x1 pointwise convolution (stride=1, pad=0, groups=1)
  if (k === 1 && stride === 1 && pad === 0 && groups === 1) {
    for (let oc = 0; oc < outC; oc++) {
      const bias = b[oc];
      const outBase = oc * outHW;
      const wBase = oc * inC;
      out.fill(bias, outBase, outBase + outHW);
      for (let ic = 0; ic < inC; ic++) {
        const wVal = w[wBase + ic];
        const inBase = ic * inHW;
        for (let p = 0; p < outHW; p++) {
          out[outBase + p] += input[inBase + p] * wVal;
        }
      }
      if (act !== 'none') {
        for (let p = 0; p < outHW; p++) {
          out[outBase + p] = applyAct(out[outBase + p], act);
        }
      }
    }
    return { data: out, h: outH, w: outW, c: outC };
  }

  // Fast path 2: Depthwise convolution (groups === inC === outC)
  if (groups === inC && outC === inC) {
    const kk = k * k;
    for (let c = 0; c < outC; c++) {
      const bias = b[c];
      const inBase = c * inHW;
      const outBase = c * outHW;
      const wBase = c * kk;
      for (let oh = 0; oh < outH; oh++) {
        const ih0 = oh * stride - pad;
        const outRow = outBase + oh * outW;
        for (let ow = 0; ow < outW; ow++) {
          const iw0 = ow * stride - pad;
          let sum = bias;
          for (let kh = 0; kh < k; kh++) {
            const ih = ih0 + kh;
            if (ih < 0 || ih >= inH) continue;
            const inRow = inBase + ih * inW;
            const wRow = wBase + kh * k;
            for (let kw = 0; kw < k; kw++) {
              const iw = iw0 + kw;
              if (iw < 0 || iw >= inW) continue;
              sum += input[inRow + iw] * w[wRow + kw];
            }
          }
          out[outRow + ow] = act === 'none' ? sum : applyAct(sum, act);
        }
      }
    }
    return { data: out, h: outH, w: outW, c: outC };
  }

  // General Conv2d (e.g. initial 3x3 stem)
  const kk = k * k;
  const inCPerG = inC / groups;
  for (let oc = 0; oc < outC; oc++) {
    const bias = b[oc];
    const outBase = oc * outHW;
    const wOcBase = oc * inCPerG * kk;
    for (let oh = 0; oh < outH; oh++) {
      const ih0 = oh * stride - pad;
      const outRow = outBase + oh * outW;
      for (let ow = 0; ow < outW; ow++) {
        const iw0 = ow * stride - pad;
        let sum = bias;
        for (let ic = 0; ic < inCPerG; ic++) {
          const inBase = ic * inHW;
          const wBase = wOcBase + ic * kk;
          for (let kh = 0; kh < k; kh++) {
            const ih = ih0 + kh;
            if (ih < 0 || ih >= inH) continue;
            const inRow = inBase + ih * inW;
            const wRow = wBase + kh * k;
            for (let kw = 0; kw < k; kw++) {
              const iw = iw0 + kw;
              if (iw < 0 || iw >= inW) continue;
              sum += input[inRow + iw] * w[wRow + kw];
            }
          }
        }
        out[outRow + ow] = act === 'none' ? sum : applyAct(sum, act);
      }
    }
  }
  return { data: out, h: outH, w: outW, c: outC };
}

function runSE(tensor, layer) {
  const { data, h, w, c } = tensor;
  const hw = h * w;
  const { in_c: inC, squeeze_c: sqC, fc1W, fc1B, fc2W, fc2B } = layer;

  // Global average pool
  const avg = new Float32Array(inC);
  const invHW = 1 / hw;
  for (let ch = 0; ch < inC; ch++) {
    const base = ch * hw;
    let s = 0;
    for (let p = 0; p < hw; p++) s += data[base + p];
    avg[ch] = s * invHW;
  }

  // FC1 + ReLU
  const hidden = new Float32Array(sqC);
  for (let o = 0; o < sqC; o++) {
    let s = fc1B[o];
    const wBase = o * inC;
    for (let i = 0; i < inC; i++) s += avg[i] * fc1W[wBase + i];
    hidden[o] = s > 0 ? s : 0;
  }

  // FC2 + Hardsigmoid + scale input in-place
  for (let ch = 0; ch < inC; ch++) {
    let s = fc2B[ch];
    const wBase = ch * sqC;
    for (let i = 0; i < sqC; i++) s += hidden[i] * fc2W[wBase + i];
    const scale = applyAct(s, 'hardsigmoid');
    const base = ch * hw;
    for (let p = 0; p < hw; p++) data[base + p] *= scale;
  }
  return { data, h, w, c };
}

function runLinear(input, layer) {
  const { in_f: inF, out_f: outF, w, b } = layer;
  const out = new Float32Array(outF);
  for (let o = 0; o < outF; o++) {
    let s = b[o];
    const wBase = o * inF;
    for (let i = 0; i < inF; i++) s += input[i] * w[wBase + i];
    out[o] = s;
  }
  return out;
}

function softmax(logits) {
  let maxV = -Infinity;
  for (let i = 0; i < logits.length; i++) {
    if (logits[i] > maxV) maxV = logits[i];
  }
  const probs = new Float32Array(logits.length);
  let sum = 0;
  for (let i = 0; i < logits.length; i++) {
    const e = Math.exp(logits[i] - maxV);
    probs[i] = e;
    sum += e;
  }
  const inv = 1 / (sum || 1);
  for (let i = 0; i < logits.length; i++) probs[i] *= inv;
  return probs;
}

export class ZoneClassifierModel {
  constructor() {
    this.loaded = false;
    this.manifest = null;
    this.layers = [];
  }

  async load(manifestUrl = './models/mobilenetv3_zone.json') {
    const res = await fetch(manifestUrl);
    if (!res.ok) throw new Error(`Failed to fetch model manifest (${res.status})`);
    const manifest = await res.json();

    const baseUrl = manifestUrl.slice(0, manifestUrl.lastIndexOf('/') + 1);
    const binRes = await fetch(baseUrl + manifest.weights_file);
    if (!binRes.ok) throw new Error(`Failed to fetch model weights (${binRes.status})`);
    const buffer = await binRes.arrayBuffer();

    this.loadFromMemory(manifest, buffer);
    return manifest;
  }

  loadFromMemory(manifest, buffer) {
    this.manifest = manifest;
    const decodeLayer = (layer) => {
      if (layer.type === 'conv2d') {
        return {
          ...layer,
          w: decodeTensor(buffer, layer.weight),
          b: decodeTensor(buffer, layer.bias),
        };
      }
      if (layer.type === 'se') {
        return {
          ...layer,
          fc1W: decodeTensor(buffer, layer.fc1_w),
          fc1B: decodeTensor(buffer, layer.fc1_b),
          fc2W: decodeTensor(buffer, layer.fc2_w),
          fc2B: decodeTensor(buffer, layer.fc2_b),
        };
      }
      if (layer.type === 'inverted_residual') {
        return {
          ...layer,
          sublayers: layer.sublayers.map(decodeLayer),
        };
      }
      if (layer.type === 'linear') {
        return {
          ...layer,
          w: decodeTensor(buffer, layer.weight),
          b: decodeTensor(buffer, layer.bias),
        };
      }
      return layer;
    };

    this.layers = manifest.layers.map(decodeLayer);
    this.loaded = true;
  }

  preprocessImageData(imageData) {
    const size = this.manifest.input_size;
    const [mR, mG, mB] = this.manifest.mean;
    const [sR, sG, sB] = this.manifest.std;
    const { data, width, height } = imageData;
    const hw = size * size;
    const tensor = new Float32Array(3 * hw);

    const inv255 = 1 / 255;
    if (width === size && height === size) {
      for (let i = 0, p = 0; p < hw; p++, i += 4) {
        tensor[p] = (data[i] * inv255 - mR) / sR;
        tensor[hw + p] = (data[i + 1] * inv255 - mG) / sG;
        tensor[2 * hw + p] = (data[i + 2] * inv255 - mB) / sB;
      }
    } else {
      // Nearest/bilinear fallback if caller passed non-160x160 ImageData
      for (let y = 0; y < size; y++) {
        const sy = Math.min(height - 1, Math.floor((y * height) / size));
        for (let x = 0; x < size; x++) {
          const sx = Math.min(width - 1, Math.floor((x * width) / size));
          const i = (sy * width + sx) * 4;
          const p = y * size + x;
          tensor[p] = (data[i] * inv255 - mR) / sR;
          tensor[hw + p] = (data[i + 1] * inv255 - mG) / sG;
          tensor[2 * hw + p] = (data[i + 2] * inv255 - mB) / sB;
        }
      }
    }
    return tensor;
  }

  predictFromTensor(chwTensor) {
    if (!this.loaded) throw new Error('Model not loaded');
    const size = this.manifest.input_size;
    const t0 = performance.now();

    let cur = { data: chwTensor, h: size, w: size, c: 3 };
    let vec = null;

    for (const layer of this.layers) {
      if (layer.type === 'conv2d') {
        cur = runConv2d(cur.data, cur.h, cur.w, layer);
      } else if (layer.type === 'inverted_residual') {
        const identity = cur;
        let x = cur;
        for (const sub of layer.sublayers) {
          if (sub.type === 'conv2d') {
            x = runConv2d(x.data, x.h, x.w, sub);
          } else if (sub.type === 'se') {
            x = runSE(x, sub);
          }
        }
        if (layer.use_res_connect) {
          const n = x.data.length;
          for (let i = 0; i < n; i++) x.data[i] += identity.data[i];
        }
        cur = x;
      } else if (layer.type === 'global_avg_pool') {
        const { data, h, w, c } = cur;
        const hw = h * w;
        const invHW = 1 / hw;
        vec = new Float32Array(c);
        for (let ch = 0; ch < c; ch++) {
          const base = ch * hw;
          let s = 0;
          for (let p = 0; p < hw; p++) s += data[base + p];
          vec[ch] = s * invHW;
        }
      } else if (layer.type === 'linear') {
        vec = runLinear(vec, layer);
      } else if (layer.type === 'act') {
        for (let i = 0; i < vec.length; i++) vec[i] = applyAct(vec[i], layer.act);
      }
    }

    const probs = softmax(vec);
    const latencyMs = performance.now() - t0;

    let bestIdx = 0;
    let bestConf = -1;
    const scores = {};
    const ranked = [];
    for (let i = 0; i < this.manifest.classes.length; i++) {
      const cls = this.manifest.classes[i];
      const p = probs[i];
      scores[cls] = p;
      ranked.push({ zone: cls, confidence: p });
      if (p > bestConf) {
        bestConf = p;
        bestIdx = i;
      }
    }
    ranked.sort((a, b) => b.confidence - a.confidence);

    return {
      zone: this.manifest.classes[bestIdx],
      confidence: bestConf,
      scores,
      ranked,
      logits: Array.from(vec),
      latencyMs,
    };
  }

  predictFromImageData(imageData) {
    const tensor = this.preprocessImageData(imageData);
    return this.predictFromTensor(tensor);
  }
}
