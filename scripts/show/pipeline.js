// The "Fail this job" model for the pipeline picture. Everything it needs is
// in data- attributes the build wrote (data-job, data-needs, data-anyway); the
// page reads fine without it. Text is only ever set with textContent.
(function () {
  'use strict';
  var LABEL = { failed: 'failed', skipped: 'skipped', anyway: 'runs anyway' };

  function setup(fig) {
    var items = Array.prototype.slice.call(fig.querySelectorAll('.pl-job'));
    var byId = {}, failed = {};
    items.forEach(function (li) { byId[li.getAttribute('data-job')] = li; });

    function needs(li) {
      var n = li.getAttribute('data-needs');
      return n ? n.split(' ').filter(function (x) { return byId[x]; }) : [];
    }

    // Same rule as statuses() in show_pipeline.py: a job whose need failed or
    // was skipped is skipped unless its if: says always()/failure(); a job
    // that runs anyway counts as having run for whatever needs it.
    function compute() {
      var memo = {};
      function st(id, seen) {
        if (memo[id]) return memo[id];
        if (seen[id]) return 'ok';          // a loop; the build refuses these
        seen[id] = true;
        var li = byId[id], r;
        if (failed[id]) r = 'failed';
        else if (needs(li).some(function (n) {
          var s = st(n, seen); return s === 'failed' || s === 'skipped';
        })) r = li.hasAttribute('data-anyway') ? 'anyway' : 'skipped';
        else r = 'ok';
        delete seen[id];
        memo[id] = r;
        return r;
      }
      items.forEach(function (li) { st(li.getAttribute('data-job'), {}); });
      return memo;
    }

    var tools = document.createElement('p');
    tools.className = 'pl-tools';
    var reset = document.createElement('button');
    reset.type = 'button';
    reset.textContent = 'Reset';
    var status = document.createElement('p');
    status.className = 'pl-status';
    status.setAttribute('role', 'status');
    status.setAttribute('aria-live', 'polite');
    var buttons = {};

    function title(li) {
      return li.querySelector('.pl-title').textContent;
    }

    function update(announceId) {
      var s = compute(), skipped = [], anyway = [];
      items.forEach(function (li) {
        var id = li.getAttribute('data-job'), v = s[id];
        if (v === 'ok') li.removeAttribute('data-state');
        else li.setAttribute('data-state', v);
        li.querySelector('.pl-state').textContent = LABEL[v] || '';
        buttons[id].setAttribute('aria-pressed', failed[id] ? 'true' : 'false');
        buttons[id].textContent = failed[id] ? 'Failed (undo)' : 'Fail this job';
        if (v === 'skipped') skipped.push(title(li));
        if (v === 'anyway') anyway.push(title(li));
      });
      var any = Object.keys(failed).length > 0;
      reset.disabled = !any;
      if (!any) {
        status.textContent = announceId ? 'All jobs run.' : '';
        return;
      }
      status.textContent = 'Failed: ' + Object.keys(failed).map(function (k) {
        return title(byId[k]);
      }).join(', ') + '. Skipped: ' + (skipped.join(', ') || 'none') +
        '. Runs anyway: ' + (anyway.join(', ') || 'none') + '.';
    }

    items.forEach(function (li) {
      var id = li.getAttribute('data-job');
      var b = document.createElement('button');
      b.type = 'button';
      b.setAttribute('aria-pressed', 'false');
      b.addEventListener('click', function () {
        if (failed[id]) delete failed[id]; else failed[id] = true;
        update(id);
      });
      buttons[id] = b;
      var p = document.createElement('p');
      p.className = 'pl-tools';
      p.appendChild(b);
      li.querySelector('details').appendChild(p);
    });

    reset.addEventListener('click', function () {
      failed = {};
      update('reset');
    });
    tools.appendChild(reset);
    fig.appendChild(tools);
    fig.appendChild(status);
    update(null);
  }

  Array.prototype.forEach.call(
    document.querySelectorAll('[data-show="pipeline"]'), setup);
}());
