(() => {
  'use strict';
  const buttons = Array.from(document.querySelectorAll('button'));
  const anchor = buttons.find(b => b.textContent.includes('接管手動')) ||
                 buttons.find(b => b.textContent.includes('更多功能'));
  if (!anchor || document.getElementById('duck-laser-control')) return;
  const button = document.createElement('button');
  button.type = 'button';
  button.id = 'duck-laser-control';
  button.className = anchor.className;
  button.textContent = '追紅點';
  button.disabled = true;
  anchor.after(button);
  const message = document.createElement('span');
  message.setAttribute('role', 'status');
  button.after(message);

  let state, busy = false, version = 0;
  function render() {
    const game = state?.game || {};
    const standalone = game.mode === 'laser' && game.state === 'active';
    const chasing = state?.cruise && state.phase === 'chase';
    const seeking = state?.cruise && state.phase === 'search';
    button.textContent = standalone ? '停止追紅點' : chasing ? '巡航追蹤中' : seeking ? '正在找紅點' : '追紅點';
    button.disabled = busy || !state || chasing || seeking || game.state === 'starting' ||
                      (game.state === 'active' && !standalone);
    button.setAttribute('aria-pressed', String(Boolean(standalone || chasing || seeking)));
  }
  async function refresh() {
    const request = ++version;
    try {
      const res = await fetch('/api/laser', {cache: 'no-store'});
      if (!res.ok) throw new Error();
      const next = await res.json();
      if (request === version) state = next;
    } catch {
      if (request === version) state = undefined;
    }
    render();
  }
  button.addEventListener('click', async () => {
    if (button.disabled || !state) return;
    const game = state.game || {};
    const stop = game.mode === 'laser' && game.state === 'active';
    const body = stop ? {action: 'stop', session: game.session} : {action: 'start', cruise: state.cruise};
    busy = true;
    ++version;
    message.textContent = '';
    render();
    try {
      const res = await fetch('/api/laser', {method: 'POST', headers: {
        'Content-Type': 'application/json', 'X-Duck-Mobile': '1'}, body: JSON.stringify(body)});
      const data = res.headers.get('Content-Type')?.includes('application/json') ? await res.json() :
                   {error: await res.text()};
      if (!res.ok || !data.ok) throw new Error(data.error || '追蹤未啟動');
    } catch (err) {
      message.textContent = err.message;
    } finally {
      await refresh();
      busy = false;
      render();
    }
  });
  async function poll() {
    if (!document.hidden && !busy) await refresh();
    window.setTimeout(poll, 1500);
  }
  poll();
})();
