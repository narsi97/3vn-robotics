// Copyright 2026 3VN Systems
// SPDX-License-Identifier: Apache-2.0
//
// The recorder's picture encoder, in a worker of its own. lab.js hands it
// a camera frame already shrunk to the episode's size (an ImageBitmap,
// transferred, not copied) and gets a JPEG back. The real arm's loop runs
// on the page's main thread, and encoding two cameras 30 times a second
// there made it miss about a third of its cycles: the arm then followed
// the controller in steps. Here the encoding costs that loop nothing.

const canvases = {};

onmessage = async ({ data: { cam, n, bitmap, width, height, quality } }) => {
  try {
    const canvas = canvases[cam] || (canvases[cam] = new OffscreenCanvas(width, height));
    canvas.getContext('2d').drawImage(bitmap, 0, 0, width, height);
    bitmap.close();
    postMessage({ cam, n, blob: await canvas.convertToBlob({ type: 'image/jpeg', quality }) });
  } catch (error) {
    postMessage({ cam, n, error: String(error && error.message ? error.message : error) });
  }
};
