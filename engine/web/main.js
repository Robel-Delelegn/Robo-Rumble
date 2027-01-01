// Plays the match: intro, rounds as they become ready, final result. The sound track is the clock.
import { Arena, unpack } from './arena.js';
import { Hud } from './hud.js';

const $ = (id) => document.getElementById(id);
const info = await (await fetch('info')).json();
const video = info.mode === 'video';
const names = info.names;
for (const [id, k] of [['first', 0], ['second', 1]]) {
  $(id).querySelector('b').textContent = names[k]; $(id).querySelector('b').style.color = info.text[k];
  $(id).querySelector('small').textContent = info.people[k];
}
document.title = `${names[0]} vs ${names[1]} - Robo-Rumble`;
await Promise.all([document.fonts.load('700 40px Barlow'), document.fonts.load('500 40px Barlow')]);

const arena = new Arena($('arena'), unpack(await (await fetch('scene')).arrayBuffer()), info.colors, video, info);
const hud = new Hud($('hud'), info);
const audio = new AudioContext();
const volume = audio.createGain();
volume.connect(audio.destination);

const rounds = [], sounds = new Map();
let part = { kind: 'lobby' }, begun = 0, paused = null, source = null, failed = null, shown = 0, busy = false;

function resize() {
  const ratio = video ? 1 : Math.min(2, devicePixelRatio), [w, h] = video ? [1920, 1080] : [innerWidth, innerHeight];
  arena.size(w, h, ratio);
  $('hud').width = Math.round(w * ratio); $('hud').height = Math.round(h * ratio);
}
addEventListener('resize', resize);
resize();

async function get(path) {
  for (;;) {
    const r = await fetch(path);
    if (r.ok) return r.arrayBuffer();
    if (r.status !== 503) throw new Error(await r.text() || 'The match stopped unexpectedly.');
  }
}
const loadSound = (name) => {
  if (!sounds.has(name)) sounds.set(name, get(`sound/${name}`).then(b => audio.decodeAudioData(b)));
  return sounds.get(name);
};
const loading = [];
const loadRound = (i) => loading[i] ??= get(`round/${i}`).then(b => rounds[i] = unpack(b));

const length = (p) => p.kind === 'intro' ? info.intro : p.kind === 'final' ? info.final : info.lead + p.round.seconds + info.tail;

async function play(next, at = 0) {
  busy = true;
  if (!video) {
    const buffer = await loadSound(next.kind === 'round' ? `${next.round.index}.wav` : `${next.kind}.wav`);
    source?.stop();
    source = audio.createBufferSource();
    source.buffer = buffer; source.connect(volume); source.start(0, at);
    begun = audio.currentTime - at;
    if (paused !== null) paused = at;
  }
  part = next; busy = false; shown = -1;
  if (next.kind === 'round' && next.round.more) loadRound(next.round.index + 1).then(r => loadSound(`${r.index}.wav`)).catch(fail);
  buttons();
}

async function advance() {
  busy = true;
  try {
    if (part.kind === 'intro') await play({ kind: 'round', round: await loadRound(0) });
    else if (part.kind === 'round') await play(part.round.more ? { kind: 'round', round: await loadRound(part.round.index + 1) } : { kind: 'final', rounds: rounds.slice() });
  } catch (e) { fail(e); }
}

function fail(e) {
  failed = e; source?.stop(); part = { kind: 'lobby' };
  $('lobby').hidden = false; $('start').hidden = true; $('note').textContent = e.message;
}

// Works out what to show at time t of the current part, and draws it.
function draw(t, dt, clock) {
  let state = { kind: part.kind, t, rounds: part.rounds };
  if (part.kind === 'lobby' || part.kind === 'intro') {
    if (opening) arena.pose(opening, 0);
    arena.excited = part.kind === 'intro' ? .5 : .1;
    arena.direct('intro', part.kind === 'intro' ? t : 0, dt, null);
  } else if (part.kind === 'final') {
    arena.excited = 1; arena.direct('final', clock, dt, rounds.at(-1).match_winner);
  } else {
    const r = part.round, fight = t - info.lead, end = r.seconds;
    const mode = fight < 0 ? 'ready' : fight < end ? 'fight' : 'result';
    const before = r.index ? rounds[r.index - 1].score : [0, 0];
    arena.pose(r, Math.max(0, fight) / r.dt);
    const wide = r.channels.length, i = Math.min(r.frames - 1, Math.max(0, Math.floor(fight / r.dt)));
    const heat = mode === 'result' ? 1 : fight > 0 ? .25 + Math.min(.6, r.sounds[i * wide] / 900) : .2;
    arena.excited += (heat - arena.excited) * (dt ? 1 - Math.exp(-dt * 3) : 1);
    arena.direct(mode, clock, dt, r.winner);
    Object.assign(state, { mode, round: r, fight, after: fight - end, seconds: Math.min(Math.max(0, fight), end), score: mode === 'result' && fight - end > .5 ? r.score : before });
  }
  arena.moveCrowd(clock);
  arena.placeTags(part.kind === 'intro' || part.kind === 'round');
  arena.render();
  hud.draw(state);
}

let opening = null, before = performance.now();
function frame(now) {
  const dt = Math.min(.1, (now - before) / 1000);
  before = now;
  const t = part.kind === 'lobby' ? now / 1000 : paused ?? audio.currentTime - begun;
  const jumped = shown < 0; shown = t;
  draw(t, jumped ? 0 : paused === null ? dt : 0.0001, now / 1000);
  if (part.kind !== 'lobby' && part.kind !== 'final' && !busy && paused === null && t >= length(part)) advance();
  requestAnimationFrame(frame);
}

function buttons() {
  $('jump').replaceChildren(...rounds.filter(Boolean).map((r) => {
    const b = document.createElement('button');
    b.textContent = r.sudden ? 'Sudden death' : `Round ${r.index + 1}`;
    b.className = part.round === r ? 'now' : '';
    b.onclick = () => play({ kind: 'round', round: r });
    // Later rounds stay hidden until they have been shown once.
    b.hidden = r.index > seen;
    return b;
  }));
}
let seen = -1;
const watch = setInterval(() => { if (part.kind === 'round' && part.round.index > seen) { seen = part.round.index; buttons(); } }, 200);

async function begin() {
  await audio.resume();
  $('start').disabled = true; $('start').textContent = 'Computing round 1';
  if (info.mode === 'fight') await fetch('start', { method: 'POST' });
  try { await loadRound(0); await play({ kind: 'intro' }); } catch (e) { return fail(e); }
  $('lobby').hidden = true; $('bar').hidden = false;
}

if (video) {
  $('lobby').hidden = true;
  clearInterval(watch);
  for (let i = 0; ; i++) if (!(await loadRound(i)).more) break;
  opening = rounds[0];
  const parts = [{ kind: 'intro' }, ...rounds.map(round => ({ kind: 'round', round })), { kind: 'final', rounds }];
  const both = document.createElement('canvas'), w = both.width = 1920, h = both.height = 1080, g = both.getContext('2d');
  let n = 0;
  const sending = [];
  for (part of parts) {
    const frames = Math.round(length(part) * info.fps);
    for (let i = 0; i < frames; i++, n++) {
      draw(i / info.fps, i || part.kind === 'final' ? 1 / info.fps : 0, n / info.fps);
      g.drawImage($('arena'), 0, 0, w, h); g.drawImage($('hud'), 0, 0, w, h);
      const jpeg = await new Promise(done => both.toBlob(done, 'image/jpeg', .93));
      sending.push(fetch(`frame?i=${n}`, { method: 'POST', body: jpeg }));
      if (sending.length > 3) await sending.shift();
    }
  }
  await Promise.all(sending);
  await fetch('frames-done', { method: 'POST' });
} else {
  opening = unpack(await (await fetch('opening')).arrayBuffer());
  const allow = (text) => { $('start').disabled = false; $('start').textContent = text; $('start').onclick = begin; $('start').focus(); };
  let waiting = info.mode === 'fight';
  if (waiting) $('start').textContent = 'Connecting both robots'; else allow('Watch');
  const ask = async () => {                 // also tells the server that this window is still open
    const s = await (await fetch('status')).json();
    if (!waiting) return;
    $('lines').replaceChildren(...s.lines.map(({ text, ok }) => Object.assign(document.createElement('li'), { textContent: text, className: ok ? '' : 'bad' })));
    if (s.error) { waiting = false; $('start').hidden = true; $('note').textContent = s.error; }
    else if (s.ready) { waiting = false; allow('Start'); }
  };
  const poll = () => ask().catch(() => {}).then(() => setTimeout(poll, waiting ? 300 : 2000));
  poll();
  requestAnimationFrame(frame);

  const pause = () => {
    if (part.kind === 'lobby') return;
    if (paused === null) { paused = audio.currentTime - begun; source?.stop(); }
    else { const at = paused; paused = null; play(part, at); }
    $('pause').textContent = paused === null ? 'Pause' : 'Continue';
  };
  const camera = () => {
    arena.free = arena.orbit.enabled = !arena.free; arena.orbit.target.copy(arena.look);
    $('camera').textContent = arena.free ? 'Camera: free' : 'Camera: auto';
  };
  const mute = () => { volume.gain.value = volume.gain.value ? 0 : 1; $('sound').textContent = volume.gain.value ? 'Sound on' : 'Sound off'; };
  const full = () => document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen();
  $('pause').onclick = pause; $('camera').onclick = camera; $('sound').onclick = mute; $('full').onclick = full;
  addEventListener('keydown', (e) => {
    if (e.target.tagName === 'BUTTON' && e.key === ' ') return;
    ({ ' ': pause, c: camera, m: mute, f: full })[e.key]?.();
  });
  let hide;
  const wake = () => { $('bar').classList.remove('quiet'); document.body.style.cursor = ''; clearTimeout(hide); hide = setTimeout(() => { $('bar').classList.add('quiet'); document.body.style.cursor = 'none'; }, 3000); };
  addEventListener('mousemove', wake); wake();
}
