/* The `layers` show: pick a file, see which layers rebuild.
 *
 * Progressive enhancement. The stack and the stage list are already readable
 * markup; this adds a list of files and marks layers "cached" or "rebuilt".
 * Everything it needs is in data- attributes written at build time. Text goes
 * in with textContent only, never innerHTML.
 *
 * The rule is a simplification of Docker's, the same one course/builder/show_layers.py
 * states: a layer rebuilds when it copies a path covering the changed file, or
 * when any earlier layer in its stage does, or when its stage's base stage
 * rebuilds, or (COPY --from) when the stage it copies from does. A path covers
 * a file by name only; Docker compares content, and this does not.
 */
(function () {
  'use strict';

  function norm(p) {
    p = String(p).trim();
    while (p.indexOf('./') === 0) p = p.slice(2);
    return p.replace(/^\/+|\/+$/g, '');
  }

  function globToRe(g) {
    var out = '^';
    for (var i = 0; i < g.length; i++) {
      var c = g[i];
      if (c === '*') out += '[^/]*';
      else if (c === '?') out += '[^/]';
      else out += c.replace(/[.+^${}()|\\\[\]]/g, '\\$&');
    }
    return new RegExp(out + '$');
  }

  function covers(src, changed) {
    var s = norm(src), c = norm(changed);
    if (s === '' || s === '.') return true;
    if (/[*?\[]/.test(s)) {
      var re = globToRe(s), parts = c.split('/');
      for (var k = 1; k <= parts.length; k++) {
        if (re.test(parts.slice(0, k).join('/'))) return true;
      }
      return false;
    }
    return c === s || c.indexOf(s + '/') === 0 || s.indexOf(c + '/') === 0;
  }

  // {stage: first rebuilt layer index, or -1 when none}
  function firstRebuilt(model, changed) {
    var by = {}, memo = {};
    model.forEach(function (s) { by[s.name] = s; });
    function first(name, busy) {
      if (Object.prototype.hasOwnProperty.call(memo, name)) return memo[name];
      if (busy.indexOf(name) >= 0 || !by[name]) return -1;
      var st = by[name], res = -1, b = busy.concat([name]);
      if (st.base && first(st.base, b) >= 0) {
        res = 0;
      } else {
        for (var k = 0; k < st.layers.length; k++) {
          var l = st.layers[k], hit = false;
          if (l.from) hit = first(l.from, b) >= 0;
          else hit = l.srcs.some(function (p) { return covers(p, changed); });
          if (hit) { res = k; break; }
        }
      }
      memo[name] = res;
      return res;
    }
    var out = {};
    model.forEach(function (s) { out[s.name] = first(s.name, []); });
    return out;
  }

  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text !== undefined) e.textContent = text;
    return e;
  }

  function parse(fig, attr) {
    try { return JSON.parse(fig.getAttribute(attr) || '[]'); }
    catch (e) { return null; }
  }

  function setup(fig) {
    var model = parse(fig, 'data-model'), files = parse(fig, 'data-files');
    if (!model || !files) return; // bad data: leave the plain markup alone
    var layers = [].slice.call(fig.querySelectorAll('.ly-layer[data-stage]'));
    var nodes = [].slice.call(fig.querySelectorAll('.ly-node[data-stage]'));
    var rows = [].slice.call(fig.querySelectorAll('.ly-stages li[data-stage]'));

    var lead = el('p', 'ly-lead', 'Choose a file you would change:');
    var list = el('div', 'ly-files');
    list.setAttribute('role', 'group');
    list.setAttribute('aria-label', 'Files to change');
    var summary = el('p', 'ly-summary',
      'Nothing chosen yet: every layer would come from the cache.');
    summary.setAttribute('role', 'status');
    summary.setAttribute('aria-live', 'polite');

    var buttons = files.map(function (f) {
      var b = el('button', '', f);
      b.type = 'button';
      b.setAttribute('aria-pressed', 'false');
      b.addEventListener('click', function () {
        var on = b.getAttribute('aria-pressed') !== 'true';
        choose(on ? f : null);
      });
      list.appendChild(b);
      return b;
    });

    function choose(f) {
      buttons.forEach(function (b) {
        b.setAttribute('aria-pressed',
          String(f !== null && b.textContent === f));
      });
      var first = f === null ? null : firstRebuilt(model, f);
      var total = 0, rebuilt = 0;
      layers.forEach(function (li) {
        var st = li.getAttribute('data-stage');
        var i = parseInt(li.getAttribute('data-i'), 10);
        var state = li.querySelector('.ly-state');
        li.classList.remove('is-cached', 'is-rebuilt');
        if (isNaN(i) || !state) return;
        total++;
        if (first === null) { state.textContent = ''; return; }
        var hit = first[st] >= 0 && i >= first[st];
        if (hit) rebuilt++;
        li.classList.add(hit ? 'is-rebuilt' : 'is-cached');
        state.textContent = hit ? 'rebuilt' : 'cached';
      });
      nodes.forEach(function (n) {
        var st = n.getAttribute('data-stage');
        n.classList.toggle('is-rebuilt', first !== null && first[st] >= 0);
      });
      rows.forEach(function (r) {
        var st = r.getAttribute('data-stage'), old = r.querySelector('.ly-rb');
        if (old) r.removeChild(old);
        if (first !== null && first[st] >= 0) {
          r.appendChild(el('b', 'ly-rb ly-tag', ' rebuilt'));
        }
      });
      summary.textContent = f === null
        ? 'Nothing chosen yet: every layer would come from the cache.'
        : 'Changing ' + f + ': ' + rebuilt + ' of ' + total +
          ' layers rebuild; the rest come from the cache.';
    }

    var anchor = fig.querySelector('.ly-stack') || fig.querySelector('.ly-filelist');
    var host = anchor ? anchor.parentNode : fig;
    var ref = anchor || null;
    host.insertBefore(lead, ref);
    host.insertBefore(list, ref);
    host.insertBefore(summary, ref);
    fig.classList.add('is-live');
  }

  // Lets course/builder/test_show_layers.py check this against the Python rule.
  if (typeof module !== 'undefined' && module.exports) {
    module.exports = { covers: covers, firstRebuilt: firstRebuilt };
    return;
  }

  function init() {
    [].forEach.call(document.querySelectorAll('[data-show="layers"]'), setup);
  }
  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', init);
  } else {
    init();
  }
})();
