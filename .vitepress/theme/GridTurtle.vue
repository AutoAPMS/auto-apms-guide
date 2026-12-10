<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'

// Easter egg: a tiny turtle walks along the lines of the 24 px dot grid, turns at grid points like turtlesim and
// leaves a fading pen trail in the AutoAPMS colors. The parent sets the size and mask.
const PITCH = 24
const SPEED = 34 // px per second
const TRAIL = 16 // grid points kept in the trail
const DIRS = [
  [1, 0],
  [0, 1],
  [-1, 0],
  [0, -1],
]

// Selector (searched in the closest section) of the content the turtle keeps clear of: it only walks in the
// margins left and right of that element, so it never crosses the center
const props = defineProps<{ avoid?: string }>()

const root = ref<HTMLElement>()
// Moved directly in each frame (no Vue re-render): the turtle with a CSS transform, the live pen segment by attributes
const turtleEl = ref<HTMLElement>()
const penEl = ref<SVGLineElement>()
const trail = ref<{ x: number; y: number }[]>([])
const visible = ref(false)

let cols = 0
let rows = 0
let rowMin = 1
let rowMax = 0
let leftMax = 0 // last column of the left margin
let rightMin = 0 // first column of the right margin
let cell = { c: 0, r: 0 }
let dir = 0
let progress = 0
let last = 0
let frame = 0
let observer: ResizeObserver | undefined
let visibility: IntersectionObserver | undefined
let onScreen = false

const center = (c: number, r: number) => ({ x: c * PITCH + PITCH / 2, y: r * PITCH + PITCH / 2 })
const inMargin = (c: number) => (c >= 1 && c <= leftMax) || (c >= rightMin && c < cols - 1)
const inside = (c: number, r: number) =>
  inMargin(c) && r >= rowMin && r <= rowMax && (c <= leftMax) === (cell.c <= leftMax)

function measure() {
  const el = root.value
  if (!el) return
  const { width, height } = el.getBoundingClientRect()
  cols = Math.floor(width / PITCH)
  rows = Math.floor(height / PITCH)
  // Stay clear of the faded top and bottom of the stage
  rowMin = 3
  rowMax = rows - 4
  leftMax = cols
  rightMin = cols
  const content = props.avoid ? el.closest('section')?.querySelector(props.avoid) : null
  if (content) {
    const c = content.getBoundingClientRect()
    const left = el.getBoundingClientRect().left
    leftMax = Math.floor((c.left - left - PITCH) / PITCH) - 1
    rightMin = Math.ceil((c.right - left + PITCH) / PITCH)
  }
  const fits = leftMax >= 3 && rowMax - rowMin > 3
  if (fits && !(inMargin(cell.c) && cell.r >= rowMin && cell.r <= rowMax)) {
    // Start in the left or right margin
    const leftSide = Math.random() < 0.5
    cell = {
      c: leftSide ? 1 + Math.floor(Math.random() * leftMax) : rightMin + Math.floor(Math.random() * (cols - 1 - rightMin)),
      r: rowMin + Math.floor(Math.random() * (rowMax - rowMin)),
    }
    trail.value = [center(cell.c, cell.r)]
    dir = 1
  }
  visible.value = fits
}

function chooseDirection() {
  // Mostly keep going, sometimes turn left or right, never reverse unless cornered
  const options = Math.random() < 0.6 ? [dir, (dir + 1) % 4, (dir + 3) % 4] : [(dir + 1) % 4, (dir + 3) % 4, dir]
  if (options[1] !== dir && Math.random() < 0.5) [options[1], options[2]] = [options[2], options[1]]
  options.push((dir + 2) % 4)
  for (const d of options) {
    if (inside(cell.c + DIRS[d][0], cell.r + DIRS[d][1])) {
      dir = d
      return
    }
  }
}

function step(now: number) {
  const dt = last ? Math.min((now - last) / 1000, 0.1) : 0
  last = now
  if (!visible.value) {
    frame = requestAnimationFrame(step)
    return
  }
  progress += (dt * SPEED) / PITCH
  while (progress >= 1) {
    progress -= 1
    cell = { c: cell.c + DIRS[dir][0], r: cell.r + DIRS[dir][1] }
    trail.value = [...trail.value, center(cell.c, cell.r)].slice(-TRAIL)
    chooseDirection()
  }
  const a = center(cell.c, cell.r)
  const x = a.x + DIRS[dir][0] * PITCH * progress
  const y = a.y + DIRS[dir][1] * PITCH * progress
  if (turtleEl.value) turtleEl.value.style.transform = `translate3d(${x}px, ${y}px, 0) rotate(${dir * 90}deg)`
  if (penEl.value) {
    penEl.value.setAttribute('x2', String(x))
    penEl.value.setAttribute('y2', String(y))
  }
  frame = requestAnimationFrame(step)
}

function start() {
  if (frame || !onScreen) return
  last = 0
  frame = requestAnimationFrame(step)
}

function stop() {
  cancelAnimationFrame(frame)
  frame = 0
}

onMounted(() => {
  if (window.matchMedia('(prefers-reduced-motion: reduce)').matches) return
  measure()
  chooseDirection()
  observer = new ResizeObserver(measure)
  // Only walk while on screen
  visibility = new IntersectionObserver(([entry]) => {
    onScreen = entry.isIntersecting
    onScreen ? start() : stop()
  })
  if (root.value) {
    observer.observe(root.value)
    visibility.observe(root.value)
  }
})

onBeforeUnmount(() => {
  stop()
  observer?.disconnect()
  visibility?.disconnect()
})
</script>

<template>
  <div ref="root" class="grid-turtle" aria-hidden="true">
    <template v-if="visible">
      <svg class="layer">
        <!-- Pen trail: older segments fade out -->
        <line
          v-for="(p, i) in trail.slice(1)"
          :key="i"
          :x1="trail[i].x"
          :y1="trail[i].y"
          :x2="p.x"
          :y2="p.y"
          :stroke="i % 2 ? '#2fcce0' : '#f35388'"
          stroke-width="1.6"
          stroke-linecap="round"
          :opacity="((i + 1) / trail.length) * 0.55"
        />
        <line
          v-if="trail.length"
          ref="penEl"
          :x1="trail[trail.length - 1].x"
          :y1="trail[trail.length - 1].y"
          :x2="trail[trail.length - 1].x"
          :y2="trail[trail.length - 1].y"
          stroke="#2fcce0"
          stroke-width="1.6"
          stroke-linecap="round"
          opacity="0.6"
        />
      </svg>
      <!-- The turtle, drawn heading right (0 deg) around its center -->
      <div ref="turtleEl" class="turtle">
        <svg viewBox="-12 -12 24 24" width="24" height="24">
          <defs>
            <linearGradient id="turtle-shell" x1="0" y1="0" x2="1" y2="1">
              <stop offset="0" stop-color="#d0488a" />
              <stop offset="1" stop-color="#22b6c8" />
            </linearGradient>
          </defs>
          <circle r="11" fill="#2fcce0" opacity="0.12" />
          <g fill="#93a1b6">
            <ellipse class="leg leg-a" cx="3.6" cy="-5.2" rx="2" ry="1.3" />
            <ellipse class="leg leg-b" cx="3.6" cy="5.2" rx="2" ry="1.3" />
            <ellipse class="leg leg-b" cx="-3.6" cy="-5.2" rx="2" ry="1.3" />
            <ellipse class="leg leg-a" cx="-3.6" cy="5.2" rx="2" ry="1.3" />
          </g>
          <path d="M -7 0 L -9.5 0" stroke="#93a1b6" stroke-width="1.6" stroke-linecap="round" />
          <circle cx="8.2" cy="0" r="2.6" fill="#93a1b6" />
          <ellipse rx="7" ry="5.6" fill="url(#turtle-shell)" stroke="#0b0f17" stroke-width="1" />
          <path d="M -3 -3 L 0 -1 L 3 -3 M -3 3 L 0 1 L 3 3 M 0 -1 L 0 1" stroke="#ffffff" stroke-opacity="0.45"
            stroke-width="0.8" fill="none" />
        </svg>
      </div>
    </template>
  </div>
</template>

<style scoped>
.grid-turtle {
  position: absolute;
  inset: 0;
  overflow: hidden;
  pointer-events: none;
}

.layer {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  overflow: visible;
}

.turtle {
  position: absolute;
  top: -12px;
  left: -12px;
  width: 24px;
  height: 24px;
}

.turtle svg {
  display: block;
}

/* Paddling legs */
.leg {
  transform-box: fill-box;
  transform-origin: center;
  animation: paddle 0.5s ease-in-out infinite alternate;
}

.leg-b {
  animation-delay: -0.25s;
}

@keyframes paddle {
  from {
    transform: translateX(-0.9px);
  }
  to {
    transform: translateX(0.9px);
  }
}
</style>
