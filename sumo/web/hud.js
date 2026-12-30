// Names, score, clock, countdown and results, drawn on a canvas so the video gets them too.
const HURRY = '#ff5a4d', INK = '#f2f3f5', SOFT = '#c9ccd2', PANEL = 'rgba(10,11,14,.86)';

const HOW = { 'out of ring': 'Ring out', 'knocked over': 'Knock-out', forfeit: 'Program failed', time: 'Nearer the centre', 'physics fault': 'Physics fault' };

export class Hud {
  constructor(element, info) {
    this.c = element; this.g = element.getContext('2d'); this.info = info;
  }

  color(k) { return k === null ? INK : this.info.text[k]; }

  text(s, x, y, size, { color = INK, align = 'center', weight = 700, width } = {}) {
    const g = this.g;
    g.font = `${weight} ${size}px Barlow, sans-serif`; g.fillStyle = color; g.textAlign = align; g.textBaseline = 'middle';
    g.fillText(s, x, y, width);
  }

  // Everything is laid out for a height of 1080 and scaled to the window.
  draw(s) {
    const g = this.g, k = this.c.height / 1080, W = this.c.width / k, H = 1080;
    g.setTransform(1, 0, 0, 1, 0, 0); g.clearRect(0, 0, this.c.width, this.c.height); g.setTransform(k, 0, 0, k, 0, 0);
    if (!s || s.kind === 'lobby') return;
    if (s.kind === 'intro') return this.intro(s, W, H);
    if (s.kind === 'final') return this.final(s, W, H);
    this.board(s, W);
    if (s.mode === 'ready') this.countdown(s, W, H);
    else if (s.mode === 'fight' && s.fight < .9) this.big('FIGHT', W, H, 1 - s.fight / .9);
    else if (s.mode === 'result') this.result(s, W, H);
    const left = this.info.limit - s.fight;
    if (s.mode === 'fight' && left < 10 && left > 7) this.strip('10 seconds left. Nearer the centre wins', W, 206, HURRY);
  }

  board(s, W) {
    const g = this.g, n = this.info.names, half = Math.min(620, W / 2 - 40), mid = W / 2, y = 34, h = 84;
    g.fillStyle = PANEL; g.beginPath(); g.roundRect(mid - half, y, half * 2, h, 8); g.fill();
    g.fillStyle = this.color(0); g.fillRect(mid - half, y + h - 6, half - 120, 6);
    g.fillStyle = this.color(1); g.fillRect(mid + 120, y + h - 6, half - 120, 6);
    const room = half - 120 - 118;
    for (const [k, x, align] of [[0, mid - half + 26, 'left'], [1, mid + half - 26, 'right']]) {
      this.text(n[k], x, y + 30, 42, { align, width: room });
      this.text(this.info.people[k], x, y + 62, 22, { align, width: room, color: SOFT, weight: 500 });
    }
    this.text(String(s.score[0]), mid - 156, y + 41, 64, { color: this.color(0) });
    this.text(String(s.score[1]), mid + 156, y + 41, 64, { color: this.color(1) });
    const left = Math.max(0, this.info.limit - s.seconds), whole = Math.ceil(left - 1e-6);
    this.text(left <= 10 ? left.toFixed(1) : `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, '0')}`, mid, y + 42, 58, { color: left <= 10 ? HURRY : INK });
    const label = s.round.sudden ? 'Sudden death' : `Round ${s.round.index + 1} of ${this.info.rounds}`;
    g.fillStyle = PANEL; g.beginPath(); g.roundRect(mid - 100, y + h, 200, 44, [0, 0, 8, 8]); g.fill();
    this.text(label, mid, y + h + 23, 28, { color: SOFT, weight: 500 });
  }

  big(word, W, H, alpha, scale = 1) {
    const g = this.g;
    g.save(); g.globalAlpha = Math.max(0, Math.min(1, alpha * 1.6)); g.shadowColor = 'rgba(0,0,0,.7)'; g.shadowBlur = 30;
    this.text(word, W / 2, H * .47, 250 * scale); g.restore();
  }

  countdown(s, W, H) {
    const { card, beat } = this.info;
    if (s.t < card) {
      this.strip(s.round.sudden ? 'Sudden death' : `Round ${s.round.index + 1}`, W, H * .44, INK, 110, 190, s.round.start);
      return;
    }
    const k = (s.t - card) / beat, n = 3 - Math.floor(k), f = k % 1;
    if (n > 0) this.big(String(n), W, H, 1.1 - f, 1.25 - .25 * Math.min(1, f * 5));
  }

  strip(text, W, y, color, size = 46, height = 74, small) {
    const g = this.g;
    g.fillStyle = PANEL; g.fillRect(0, y - height / 2, W, height);
    this.text(text, W / 2, small ? y - 22 : y + 2, size, { color, width: W - 80 });
    if (small) this.text(small, W / 2, y + height / 2 - 36, 40, { color: SOFT, weight: 500 });
  }

  result(s, W, H) {
    if (s.after < .5) return;
    const r = s.round, [a, b] = r.from_centre.map(x => x.toFixed(2));
    const how = r.reason === 'time' ? (r.winner === null ? `Time is up: both ${a} m from the centre` : `Time is up: ${r.winner ? b : a} m from the centre against ${r.winner ? a : b} m`)
      : `${HOW[r.reason] ?? r.reason} after ${r.seconds.toFixed(1)} s`;
    const name = r.winner === null ? 'Draw' : `${this.info.names[r.winner]} wins the round`;
    this.strip(name, W, H * .8, this.color(r.winner), 88, 170, how);
  }

  intro(s, W, H) {
    const a = Math.min(1, s.t * 2) * Math.min(1, Math.max(0, (this.info.intro - s.t) * 3)), g = this.g, n = this.info.names, y = H * .8;
    g.save(); g.globalAlpha = a; g.fillStyle = PANEL; g.fillRect(0, y - 95, W, 190);
    this.text(n[0], W / 2 - 80, y - 10, 100, { color: this.color(0), align: 'right', width: W / 2 - 130 });
    this.text(n[1], W / 2 + 80, y - 10, 100, { color: this.color(1), align: 'left', width: W / 2 - 130 });
    this.text('vs', W / 2, y - 6, 50, { color: SOFT, weight: 500 });
    this.text(`${this.info.people[0]} against ${this.info.people[1]}`, W / 2, y + 62, 32, { color: SOFT, weight: 500 });
    g.restore();
  }

  final(s, W, H) {
    const g = this.g, last = s.rounds.at(-1), w = last.match_winner, n = this.info.names;
    const row = 50, top = H * .5 - s.rounds.length * row / 2 + 40, wide = Math.min(1120, W - 60), x = W / 2 - wide / 2;
    g.fillStyle = 'rgba(8,9,11,.72)'; g.fillRect(0, 0, W, H);
    this.text(w === null ? 'The match is a draw' : `${n[w]} wins the match`, W / 2, top - 200, 130, { color: this.color(w), width: W - 80 });
    this.text(`${last.score[0]} : ${last.score[1]}`, W / 2, top - 92, 84);
    s.rounds.forEach((r, i) => {
      const y = top + i * row, o = { align: 'left', weight: 500, color: SOFT };
      g.fillStyle = i % 2 ? 'rgba(14,15,18,.80)' : 'rgba(30,32,37,.85)'; g.fillRect(x, y - row / 2, wide, row);
      this.text(r.sudden ? 'Sudden death' : `Round ${i + 1}`, x + 24, y + 1, 32, o);
      this.text(r.start, x + wide * .2, y + 1, 32, o);
      this.text(r.winner === null ? 'Draw' : n[r.winner], x + wide * .4, y + 1, 34, { align: 'left', color: this.color(r.winner), width: wide * .3 });
      this.text(HOW[r.reason] ?? r.reason, x + wide * .72, y + 1, 32, { ...o, width: wide * .15 });
      this.text(`${r.seconds.toFixed(1)} s`, x + wide - 24, y + 1, 32, { ...o, align: 'right' });
    });
  }
}
