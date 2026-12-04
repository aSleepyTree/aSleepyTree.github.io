import { localText } from './locale.js?v=3';

export function downloadMatch(record, filename) {
  const blob = new Blob([JSON.stringify(record)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const link = document.createElement('a');
  link.href = url;
  link.download = `${filename}.json`;
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 60_000);
}

export function recordCommands(commands) {
  return Object.fromEntries(Object.entries(commands).map(([slot, command = {}]) => {
    const { forward, backward, turn, turnLeft, turnRight, shoot } = command ?? {};
    return [slot, {
      forward: Boolean(forward), backward: Boolean(backward), shoot: Boolean(shoot),
      turnLeft: Boolean(turnLeft), turnRight: Boolean(turnRight),
      ...(typeof turn === 'number' && Number.isFinite(turn) && { turn }),
    }];
  }));
}

export function setupVideoExport(canvas, button, download, status, startRound) {
  const formats = typeof MediaRecorder !== 'undefined' && typeof canvas.captureStream === 'function'
    ? ['video/mp4;codecs=avc1', 'video/mp4', 'video/webm;codecs=vp8', 'video/webm']
      .filter(type => MediaRecorder.isTypeSupported(type))
    : [];
  let recorder = null;
  let loading = false;
  let lastUrl = null;

  function setStatus(text) {
    status.textContent = text;
    status.hidden = !text;
  }

  function finish() {
    if (recorder?.state === 'recording') {
      recorder.stop();
      button.disabled = true;
      setStatus(localText('正在生成视频…', 'Preparing video…'));
    }
  }

  button.hidden = !formats.length;
  button.onclick = () => {
    if (recorder) finish();
    else startRound();
  };

  function start(filename) {
    for (const mimeType of formats) {
      let stream;
      try {
        stream = canvas.captureStream(30);
        const video = new MediaRecorder(stream, { mimeType, videoBitsPerSecond: 2_500_000 });
        const chunks = [];
        let failed = false;
        video.ondataavailable = event => {
          if (event.data.size) chunks.push(event.data);
        };
        video.onerror = () => { failed = true; };
        video.onstop = () => {
          stream.getTracks().forEach(track => track.stop());
          recorder = null;
          button.disabled = loading;
          button.textContent = localText('录制新一局', 'Record a new round');
          if (!chunks.length || failed) {
            setStatus(localText('视频录制失败，请重试。', 'Video recording failed. Try again.'));
            return;
          }
          const type = (chunks[0].type || video.mimeType || mimeType).split(';')[0];
          const extension = type === 'video/mp4' ? 'mp4' : 'webm';
          if (lastUrl) URL.revokeObjectURL(lastUrl);
          lastUrl = URL.createObjectURL(new Blob(chunks, { type }));
          download.href = lastUrl;
          download.download = `${filename}.${extension}`;
          download.textContent = localText(`下载 ${extension.toUpperCase()}`, `Download ${extension.toUpperCase()}`);
          download.hidden = false;
          setStatus('');
        };
        video.start();
        recorder = video;
        button.textContent = localText('结束录制', 'Stop recording');
        setStatus(localText('正在录制对局画面', 'Recording the arena'));
        return;
      } catch {
        stream?.getTracks().forEach(track => track.stop());
      }
    }
    button.disabled = false;
    setStatus(localText('此浏览器无法开始视频录制。', 'This browser could not start video recording.'));
  }

  return { start, finish, setLoading(value) {
    loading = value;
    button.disabled = loading || recorder?.state === 'inactive';
  } };
}
