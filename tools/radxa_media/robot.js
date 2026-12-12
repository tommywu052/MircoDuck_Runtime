(() => {
  const button = document.getElementById('robot-switch');
  button.onclick = async () => {
    button.disabled = true;
    const state = document.getElementById('robot-state');
    try {
      const response = await fetch('/native/stop', {method: 'POST',
        headers: {'X-Duck-Camera': '1', 'Content-Type': 'application/json'}, body: '{}'});
      if (!response.ok) throw Error('停止收音失敗，尚未切換機器。');
      const config = await fetch('/native/robots').then(r => r.json());
      const robot = config.robots[document.getElementById('robot-select').value];
      const video = document.getElementById('video');
      if (video) video.removeAttribute('src');
      const localPage = ['127.0.0.1', 'localhost'].includes(location.hostname);
      const host = robot.host === 'localhost' ? location.hostname : robot.host;
      location.href = 'http://' + (localPage ? '127.0.0.1:' + robot.port : host + ':19543') + (location.pathname === '/camera' ? '/camera' : '/');
    } catch (error) { state.textContent = error.message; button.disabled = false; }
  };
})();
