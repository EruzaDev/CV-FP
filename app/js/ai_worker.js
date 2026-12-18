/**
 * Dedicated Web Worker for offline MobileNetV3-Small 9-zone inference.
 * Keeps 100% of neural network compute off the main UI / camera thread
 * so Android WebView stays at a smooth 60 FPS.
 */
import { ZoneClassifierModel } from './zone_model.js';

const model = new ZoneClassifierModel();

self.onmessage = async (ev) => {
  const msg = ev.data;
  if (!msg) return;

  if (msg.type === 'load') {
    try {
      const t0 = performance.now();
      await model.load(msg.manifestUrl || '../models/mobilenetv3_zone.json');
      self.postMessage({
        type: 'ready',
        loadMs: performance.now() - t0,
        classes: model.manifest.classes,
      });
    } catch (err) {
      self.postMessage({ type: 'error', message: err?.message || String(err) });
    }
    return;
  }

  if (msg.type === 'predict') {
    if (!model.loaded) {
      self.postMessage({ type: 'error', message: 'Model not loaded' });
      return;
    }
    try {
      const imageData = {
        data: new Uint8ClampedArray(msg.buffer),
        width: msg.width,
        height: msg.height,
      };
      const result = model.predictFromImageData(imageData);
      self.postMessage({
        type: 'prediction',
        reqId: msg.reqId,
        isSingleStatic: Boolean(msg.isSingleStatic),
        result,
      });
    } catch (err) {
      self.postMessage({ type: 'error', reqId: msg.reqId, message: err?.message || String(err) });
    }
  }
};
