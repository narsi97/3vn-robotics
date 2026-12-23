// Choose-to-highlight for the graph picture. Everything it shows was written
// by the build: the SVG's data-id / data-a / data-b, and each list item's
// facts. It adds no facts of its own. Text is only ever set with textContent.
(function () {
  'use strict';

  function setup(root) {
    var fig = root.closest('.show-graph') || root;
    var panel = root.querySelector('.gr-panel');
    if (!panel) return;                  // "description not fetched": no graph
    var items = {}, nodes = {}, edges, pick = null;
    Array.prototype.forEach.call(root.querySelectorAll('.gr-item'), function (li) {
      items[li.getAttribute('data-id')] = li;
    });
    Array.prototype.forEach.call(root.querySelectorAll('.gr-v'), function (g) {
      nodes[g.getAttribute('data-id')] = g;
    });
    edges = Array.prototype.slice.call(root.querySelectorAll('.gr-edge'));

    function clear() {
      fig.classList.remove('has-pick');
      Object.keys(nodes).forEach(function (k) {
        nodes[k].classList.remove('is-on', 'is-pick');
      });
      edges.forEach(function (e) { e.classList.remove('is-on'); });
      Object.keys(items).forEach(function (k) {
        items[k].classList.remove('is-pick');
        var b = items[k].querySelector('button.gr-name');
        if (b) b.setAttribute('aria-pressed', 'false');
      });
    }

    function show(id) {
      if (pick === id) { pick = null; clear(); panel.textContent = ''; return; }
      pick = id;
      clear();
      fig.classList.add('has-pick');
      if (nodes[id]) nodes[id].classList.add('is-on', 'is-pick');
      edges.forEach(function (e) {
        var a = e.getAttribute('data-a'), b = e.getAttribute('data-b');
        if (a !== id && b !== id) return;
        e.classList.add('is-on');
        [a, b].forEach(function (n) { if (nodes[n]) nodes[n].classList.add('is-on'); });
      });
      var li = items[id];
      if (!li) return;
      li.classList.add('is-pick');
      var btn = li.querySelector('button.gr-name');
      if (btn) btn.setAttribute('aria-pressed', 'true');
      // The panel repeats the item's own facts, so a screen-reader user hears
      // them where they chose, not further down the page.
      panel.textContent = '';
      var strong = document.createElement('strong');
      strong.textContent = li.querySelector('.gr-name').textContent;
      panel.appendChild(strong);
      var ul = document.createElement('ul');
      Array.prototype.forEach.call(li.querySelectorAll('.gr-facts > li'), function (f) {
        var item = document.createElement('li');
        item.textContent = f.textContent;
        ul.appendChild(item);
      });
      panel.appendChild(ul);
    }

    Object.keys(items).forEach(function (id) {
      var span = items[id].querySelector('.gr-name');
      var b = document.createElement('button');
      b.type = 'button';
      b.className = 'gr-name';
      b.setAttribute('aria-pressed', 'false');
      b.textContent = span.textContent;
      b.addEventListener('click', function () { show(id); });
      span.parentNode.replaceChild(b, span);
    });
    Object.keys(nodes).forEach(function (id) {
      nodes[id].addEventListener('click', function () { show(id); });
    });

    var first = Object.keys(items).filter(function (k) {
      return items[k].classList.contains('is-focus');
    })[0];
    if (first) show(first);
  }

  Array.prototype.forEach.call(
    document.querySelectorAll('[data-show="graph"]'), setup);
}());
