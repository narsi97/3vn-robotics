// The terminal picture: Next and Back over the lesson's steps.
//
// Everything is already in the page; without this script all steps show.
// Here the steps after the current one are hidden and two buttons move
// the current one. Nothing is fetched and nothing is stored.
for (const term of document.querySelectorAll('[data-term]')) {
  const steps = [...term.querySelectorAll('.term-step')];
  if (steps.length < 2) continue;
  let at = 0;

  const ctl = document.createElement('div');
  ctl.className = 'term-ctl';
  const back = document.createElement('button');
  back.type = 'button';
  back.textContent = 'Back';
  const next = document.createElement('button');
  next.type = 'button';
  next.textContent = 'Next';
  const pos = document.createElement('span');
  pos.className = 'term-pos';
  pos.setAttribute('aria-live', 'polite');
  ctl.append(back, next, pos);
  term.append(ctl);

  function show() {
    steps.forEach((step, i) => {
      step.hidden = i > at;
      step.classList.toggle('now', i === at);
    });
    back.disabled = at === 0;
    next.disabled = at === steps.length - 1;
    pos.textContent = `Step ${at + 1} of ${steps.length}`;
  }
  back.addEventListener('click', () => { at = Math.max(0, at - 1); show(); });
  next.addEventListener('click', () => { at = Math.min(steps.length - 1, at + 1); show(); });
  show();
}
