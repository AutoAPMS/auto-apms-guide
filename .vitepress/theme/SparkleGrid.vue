<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'

// Gently pulsating dots on the points of the 24 px dot grid, in the AutoAPMS colors. The parent sets the size and mask.
const props = withDefaults(defineProps<{ density?: number; pitch?: number }>(), {
  density: 0.035, // share of grid points that sparkle
  pitch: 24,
})

interface Sparkle {
  x: number
  y: number
  color: string
  size: number
  duration: number
  delay: number
}

const COLORS = ['#f35388', '#2fcce0', '#d0488a', '#22b6c8', '#ffffff']
const root = ref<HTMLElement>()
const sparkles = ref<Sparkle[]>([])
let observer: ResizeObserver | undefined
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
    list.push({
      // Grid dots sit in the middle of each pitch cell (background-position 0 0)
      x: (idx % cols) * props.pitch + props.pitch / 2,
      y: Math.floor(idx / cols) * props.pitch + props.pitch / 2,
      color: COLORS[Math.random() < 0.12 ? 4 : Math.floor(Math.random() * 4)],
      size: 2.4 + Math.random() * 1.6,
      duration: 3.5 + Math.random() * 4.5,
      delay: -Math.random() * 8,
    })
  }
  sparkles.value = list
}

onMounted(() => {
  generate()
  observer = new ResizeObserver(() => generate())
  if (root.value) observer.observe(root.value)
})

onBeforeUnmount(() => observer?.disconnect())
</script>

<template>
  <div ref="root" class="sparkle-grid" aria-hidden="true">
    <span
      v-for="(s, i) in sparkles"
      :key="i"
      class="sparkle"
      :style="{
        left: s.x + 'px',
        top: s.y + 'px',
        width: s.size + 'px',
        height: s.size + 'px',
        '--c': s.color,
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
  border-radius: 50%;
  background: var(--c);
  box-shadow: 0 0 6px 1px var(--c);
  opacity: 0;
  transform: translate(-50%, -50%) scale(0.5);
  animation-name: pulse;
  animation-timing-function: ease-in-out;
  animation-iteration-count: infinite;
  will-change: opacity, transform;
}

@keyframes pulse {
  0%,
  100% {
    opacity: 0;
    transform: translate(-50%, -50%) scale(0.5);
  }
  50% {
    opacity: 0.85;
    transform: translate(-50%, -50%) scale(1.15);
  }
}

@media (prefers-reduced-motion: reduce) {
  .sparkle {
    animation: none;
    opacity: 0.35;
    transform: translate(-50%, -50%);
  }
}
</style>
