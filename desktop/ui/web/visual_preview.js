const eyePanel = (side) => `
  <div style="min-width:0">
    <div class="text-sm q-mb-xs"><strong>${side} IR</strong></div>
    <div class="relative-position bg-black" style="aspect-ratio:848/480">
      <canvas ref="${side}" v-show="painted" class="absolute-full" role="img"
              aria-label="D435 ${side.toLowerCase()} infrared preview"
              style="width:100%;height:100%;object-fit:contain;display:block"></canvas>
    </div>
  </div>`;

export default {
  template: `<div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,310px),1fr));gap:12px">
               ${eyePanel('Left')}${eyePanel('Right')}
             </div>`,
  props: { endpoint: { type: String, default: '' } },
  data() {
    return { active: false, painted: false, sequence: 0, timer: null, request: null };
  },
  watch: {
    endpoint() {
      this.sequence = 0;
      this.painted = false;
      this.sync();
    },
  },
  mounted() {
    document.addEventListener('visibilitychange', this.sync);
    this.activatedPreview(true);
  },
  activated() { this.activatedPreview(true); },
  deactivated() { this.activatedPreview(false); },
  beforeUnmount() {
    document.removeEventListener('visibilitychange', this.sync);
    this.activatedPreview(false);
  },
  methods: {
    activatedPreview(active) {
      this.active = active;
      this.sync();
    },
    visible() { return this.active && !document.hidden && !!this.endpoint; },
    sync() {
      window.clearTimeout(this.timer);
      this.request?.abort();
      this.schedule();
    },
    schedule(delay = 0) {
      if (this.visible() && !this.request) {
        this.timer = window.setTimeout(() => this.readFrame(), delay);
      }
    },
    async readFrame() {
      if (!this.visible() || this.request) return;
      const request = new AbortController();
      const endpoint = this.endpoint;
      const current = () => !request.signal.aborted && this.endpoint === endpoint && this.visible();
      const started = performance.now();
      let delay = 1000 / 30;
      this.request = request;
      const deadline = window.setTimeout(() => request.abort(), 2000);
      try {
        const url = new URL((window.path_prefix || '') + endpoint, window.location.origin);
        url.searchParams.set('after', this.sequence);
        const response = await fetch(url, { signal: request.signal, cache: 'no-store' });
        if (!current() || response.status === 204) return;
        if (response.status === 404) {
          this.painted = false;
          delay = null;
          return;
        }
        if (!response.ok) throw new Error('Preview request failed');
        const sequence = Number(response.headers.get('X-Frame-Sequence'));
        if (!Number.isSafeInteger(sequence) || sequence <= this.sequence) return;
        const bitmap = await createImageBitmap(await response.blob());
        try {
          if (!current()) return;
          // Paint both halves of one capture before the browser can repaint.
          const width = bitmap.width / 2;
          const height = bitmap.height;
          for (const [canvas, x] of [[this.$refs.Left, 0], [this.$refs.Right, width]]) {
            if (canvas.width !== width) canvas.width = width;
            if (canvas.height !== height) canvas.height = height;
            canvas.getContext('2d', { alpha: false }).drawImage(bitmap, x, 0, width, height, 0, 0, width, height);
          }
          this.sequence = sequence;
          this.painted = true;
        } finally {
          bitmap.close();
        }
      } catch {
        delay = 200;
      } finally {
        window.clearTimeout(deadline);
        this.request = null;
        if (request.signal.aborted) this.schedule();
        else if (delay !== null) this.schedule(Math.max(0, delay - (performance.now() - started)));
      }
    },
  },
};
