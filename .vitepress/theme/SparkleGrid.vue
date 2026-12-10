<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'

// Status-LED-like blinking dots on the points of the 24 px dot grid, in the AutoAPMS colors. The parent sets the size.
// The fade of the grid is applied per dot (focus, edge) instead of a CSS mask, so the animation stays cheap.
const props = withDefaults(
  defineProps<{
    density?: number
    pitch?: number
    // Elliptic focus [cx, cy, rx, ry] in fractions of the size: full brightness inside 30 %, none at the ellipse
    focus?: [number, number, number, number]
    // Fade toward the top and bottom over this fraction of the height
    edge?: number
    // Elliptic area [cx, cy, rx, ry] in fractions of the size that stays free of LEDs, e.g. behind the content
    clear?: [number, number, number, number]
  }>(),
  { density: 0.012, pitch: 24, focus: undefined, edge: 0, clear: undefined },
)

interface Sparkle {
  x: number
  y: number
  color: string
  size: number
  peak: number
  pattern: string
  duration: number
  delay: number
}

const COLORS = ['#f35388', '#2fcce0', '#d0488a', '#22b6c8', '#ffffff']
const root = ref<HTMLElement>()
const sparkles = ref<Sparkle[]>([])
const paused = ref(true)
let observer: ResizeObserver | undefined
let visibility: IntersectionObserver | undefined
let lastSize = ''

function generate() {
  const el = root.value
  if (!el) return
  const { width, height } = el.getBoundingClientRect()
  const size = `${Math.round(width)}x${Math.round(height)}`
  if (size === lastSize) return
  lastSize = size
  const cols = Math.floor(width / props.pitch)
  const rows = Math.floor(height / props.pitch)
  const count = Math.round(cols * rows * props.density)
  const used = new Set<number>()
  const list: Sparkle[] = []
  for (let i = 0; i < count && used.size < cols * rows; i++) {
    let idx = Math.floor(Math.random() * cols * rows)
    while (used.has(idx)) idx = (idx + 1) % (cols * rows)
    used.add(idx)
    // Grid dots sit in the middle of each pitch cell (background-position 0 0)
    const x = (idx % cols) * props.pitch + props.pitch / 2
    const y = Math.floor(idx / cols) * props.pitch + props.pitch / 2
    if (props.clear) {
      const [cx, cy, rx, ry] = props.clear
      if (Math.hypot((x / width - cx) / rx, (y / height - cy) / ry) < 1) continue
    }
    let weight = 1
    if (props.focus) {
      const [cx, cy, rx, ry] = props.focus
      const d = Math.hypot((x / width - cx) / rx, (y / height - cy) / ry)
      weight *= Math.min(1, Math.max(0, (1 - d) / 0.7))
    }
    if (props.edge > 0) {
      const v = Math.min(y / height, 1 - y / height) / props.edge
      weight *= Math.min(1, v)
    }
    if (weight < 0.15) continue
    list.push({
      x,
      y,
      peak: 0.9 * weight,
      // Mostly single blinks, some double blinks like a heartbeat LED
      pattern: Math.random() < 0.3 ? 'led-double' : 'led-single',
      color: COLORS[Math.random() < 0.12 ? 4 : Math.floor(Math.random() * 4)],
      size: 2.6 + Math.random() * 0.8,
      duration: 7 + Math.random() * 7,
      delay: -Math.random() * 8,
    })
  }
  sparkles.value = list
}

onMounted(() => {
  generate()
  observer = new ResizeObserver(() => generate())
  // Only animate while on screen
  visibility = new IntersectionObserver(([entry]) => (paused.value = !entry.isIntersecting))
  if (root.value) {
    observer.observe(root.value)
    visibility.observe(root.value)
  }
})

onBeforeUnmount(() => {
  observer?.disconnect()
  visibility?.disconnect()
})
</script>

<template>
  <div ref="root" class="sparkle-grid" :class="{ paused }" aria-hidden="true">
    <span
      v-for="(s, i) in sparkles"
      :key="i"
      :class="['sparkle', s.pattern]"
      :style="{
        left: s.x + 'px',
        top: s.y + 'px',
        width: s.size * 3 + 'px',
        height: s.size * 3 + 'px',
        '--c': s.color,
        '--peak': s.peak,
        animationDuration: s.duration + 's',
        animationDelay: s.delay + 's',
      }"
    />
  </div>
</template>

<style scoped>
.sparkle-grid {
  position: absolute;
  inset: 0;
  overflow: hidden;
  pointer-events: none;
}

.sparkle {
  position: absolute;
  background: radial-gradient(closest-side, #ffffff 0%, var(--c) 28%, color-mix(in srgb, var(--c) 35%, transparent) 45%, transparent 100%);
  opacity: 0;
  transform: translate(-50%, -50%);
  animation-timing-function: linear;
  animation-iteration-count: infinite;
}

.led-single {
  animation-name: led-single;
}

.led-double {
  animation-name: led-double;
}

.paused .sparkle {
  animation-play-state: paused;
}

/* Hard switching with a few percent for the LED to light up and die down */
@keyframes led-single {
  0%,
  100% {
    opacity: 0;
  }
  1.5%,
  16% {
    opacity: var(--peak);
  }
  18% {
    opacity: 0;
  }
}

@keyframes led-double {
  0%,
  100% {
    opacity: 0;
  }
  1%,
  7% {
    opacity: var(--peak);
  }
  8.5%,
  13% {
    opacity: 0;
  }
  14%,
  20% {
    opacity: var(--peak);
  }
  21.5% {
    opacity: 0;
  }
}

@media (prefers-reduced-motion: reduce) {
  .sparkle {
    animation: none;
    opacity: calc(var(--peak) * 0.4);
  }
}
</style>
