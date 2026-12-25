<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'

// Easter egg: tiny turtles in the side margins of the stage instruct each other. Idle turtles wait for a build
// request (a slow "listening" ring). When one arrives, the turtle acknowledges it with a short flash, walks a few
// turtlesim-like steps and then sends the next request to another turtle in its margin. The first request of each
// margin comes from the content. Movement snaps to an invisible 24 px lattice. The parent sets the size.
const PITCH = 24
const SPEED = 34 // px per second
const ACK_TIME = 0.45 // s between arrival and the first step
const SEND_DELAY = 0.6 // s after walking before the next request leaves
const PER_SIDE = 2 // turtles in each margin
const DIRS = [
  [1, 0],
  [0, 1],
  [-1, 0],
  [0, -1],
]

// Selector (searched in the closest section) of the content the turtles keep clear of: they only walk in the
// margins left and right of that element, so nothing crosses the center
const props = defineProps<{ avoid?: string }>()

type State = 'waiting' | 'ack' | 'moving' | 'done'
interface Turtle {
  side: 0 | 1 // 0 left margin, 1 right margin
  c: number
  r: number
  dir: number
  angle: number // deg, accumulated so turns always take the short way
  progress: number
  state: State
  timer: number
  stepsLeft: number
}
interface Request {
  from: { x: number; y: number }
  to: number // turtle index
  t: number // s since sent
  duration: number
}

const root = ref<HTMLElement>()
const count = ref(0) // turtles rendered; elements are moved directly in each frame (no Vue re-render)
const turtleEls: HTMLElement[] = []
const requestEls: HTMLElement[] = []

let turtles: Turtle[] = []
let requests: (Request | null)[] = [null, null] // one in flight per margin at most
let startTimers = [0, 0]

let cols = 0
let rows = 0
let rowMin = 1
let rowMax = 0
let leftMax = 0 // last column of the left margin
let rightMin = 0 // first column of the right margin
let contentLeft = 0 // px, relative to root
let contentRight = 0
let layout = ''
let last = 0
let frame = 0
let observer: ResizeObserver | undefined
let visibility: IntersectionObserver | undefined
let onScreen = false

const center = (c: number, r: number) => ({ x: c * PITCH + PITCH / 2, y: r * PITCH + PITCH / 2 })
const colRange = (side: number) => (side === 0 ? [1, leftMax] : [rightMin, cols - 2])
const free = (t: Turtle, c: number, r: number) => {
  const [c0, c1] = colRange(t.side)
  return c >= c0 && c <= c1 && r >= rowMin && r <= rowMax && !turtles.some((o) => o !== t && o.c === c && o.r === r)
}
const ease = (t: number) => (t < 0.5 ? 2 * t * t : 1 - (-2 * t + 2) ** 2 / 2)
const position = (t: Turtle) => {
  const a = center(t.c, t.r)
  const k = t.state === 'moving' ? t.progress * PITCH : 0
  return { x: a.x + DIRS[t.dir][0] * k, y: a.y + DIRS[t.dir][1] * k }
}

function measure() {
  const el = root.value
  if (!el) return
  const box = el.getBoundingClientRect()
  cols = Math.floor(box.width / PITCH)
  rows = Math.floor(box.height / PITCH)
  // Stay clear of the faded top and bottom of the stage
  rowMin = 3
  rowMax = rows - 4
  leftMax = 0
  rightMin = cols
  const content = props.avoid ? el.closest('section')?.querySelector(props.avoid) : null
  if (content) {
    const c = content.getBoundingClientRect()
    contentLeft = c.left - box.left
    contentRight = c.right - box.left
    leftMax = Math.floor((contentLeft - PITCH) / PITCH) - 1
    rightMin = Math.ceil((contentRight + PITCH) / PITCH)
  }
  const fits = leftMax >= 3 && rowMax - rowMin > 8
  const next = fits ? [cols, rowMin, rowMax, leftMax, rightMin].join() : ''
  if (next !== layout) {
    layout = next
    reset(fits)
  }
}

function reset(fits: boolean) {
  turtles = []
  requests = [null, null]
  if (fits) {
    for (const side of [0, 1] as const) {
      const [c0, c1] = colRange(side)
      const band = (rowMax - rowMin) / PER_SIDE
      for (let i = 0; i < PER_SIDE; i++) {
        const dir = side === 0 ? 0 : 2 // look toward the content
        turtles.push({
          side,
          c: c0 + Math.floor(Math.random() * (c1 - c0 + 1)),
          r: Math.round(rowMin + band * i + band * (0.25 + Math.random() * 0.5)),
          dir,
          angle: dir * 90,
          progress: 0,
          state: 'waiting',
          timer: 0,
          stepsLeft: 0,
        })
      }
    }
    // The first request of each margin comes from the content, at different times
    startTimers = [1 + Math.random() * 2, 3 + Math.random() * 3]
  }
  count.value = turtles.length
}

function send(side: number, from: { x: number; y: number }, to: number) {
  const target = center(turtles[to].c, turtles[to].r)
  const dist = Math.hypot(target.x - from.x, target.y - from.y)
  requests[side] = { from, to, t: 0, duration: Math.min(1.6, Math.max(0.6, dist / 180)) }
}

function chooseDirection(t: Turtle) {
  // Mostly keep going, sometimes turn left or right, never reverse unless cornered
  const d = t.dir
  const options = Math.random() < 0.6 ? [d, (d + 1) % 4, (d + 3) % 4] : [(d + 1) % 4, (d + 3) % 4, d]
  if (options[1] !== d && Math.random() < 0.5) [options[1], options[2]] = [options[2], options[1]]
  options.push((d + 2) % 4)
  for (const o of options) {
    if (free(t, t.c + DIRS[o][0], t.r + DIRS[o][1])) {
      t.dir = o
      return true
    }
  }
  return false
}

function finish(t: Turtle) {
  t.progress = 0
  t.state = 'done'
  t.timer = SEND_DELAY
}

function update(dt: number) {
  for (const side of [0, 1]) {
    if (startTimers[side] > 0) {
      startTimers[side] -= dt
      if (startTimers[side] <= 0) {
        const group = turtles.map((t, i) => (t.side === side ? i : -1)).filter((i) => i >= 0)
        const to = group[Math.floor(Math.random() * group.length)]
        const y = center(turtles[to].c, turtles[to].r).y + (Math.random() - 0.5) * 120
        send(side, { x: side === 0 ? contentLeft : contentRight, y }, to)
      }
    }
    const req = requests[side]
    if (req) {
      req.t += dt
      if (req.t >= req.duration) {
        requests[side] = null
        const t = turtles[req.to]
        t.state = 'ack'
        t.timer = ACK_TIME
      }
    }
  }

  turtles.forEach((t, i) => {
    if (t.state === 'ack') {
      t.timer -= dt
      if (t.timer <= 0) {
        t.stepsLeft = 4 + Math.floor(Math.random() * 6)
        if (chooseDirection(t)) t.state = 'moving'
        else finish(t)
      }
    } else if (t.state === 'moving') {
      t.progress += (dt * SPEED) / PITCH
      while (t.progress >= 1) {
        t.progress -= 1
        t.c += DIRS[t.dir][0]
        t.r += DIRS[t.dir][1]
        if (--t.stepsLeft <= 0 || !chooseDirection(t)) {
          finish(t)
          break
        }
      }
    } else if (t.state === 'done') {
      t.timer -= dt
      if (t.timer <= 0) {
        // Instruct another turtle of the same margin, then wait for the next request
        const others = turtles.map((o, j) => (o.side === t.side && j !== i ? j : -1)).filter((j) => j >= 0)
        t.state = 'waiting'
        if (others.length) send(t.side, center(t.c, t.r), others[Math.floor(Math.random() * others.length)])
      }
    }
  })
}

function render() {
  turtles.forEach((t, i) => {
    const el = turtleEls[i]
    if (!el) return
    const p = position(t)
    el.style.transform = `translate3d(${p.x}px, ${p.y}px, 0)`
    if (el.dataset.state !== t.state) el.dataset.state = t.state
    t.angle += ((((t.dir * 90 - t.angle) % 360) + 540) % 360) - 180
    const body = el.firstElementChild?.nextElementSibling as HTMLElement | null
    if (body && body.dataset.angle !== String(t.angle)) {
      body.dataset.angle = String(t.angle)
      body.style.transform = `rotate(${t.angle}deg)`
    }
  })
  requests.forEach((req, side) => {
    const el = requestEls[side]
    if (!el) return
    if (!req) {
      el.style.opacity = '0'
      return
    }
    const to = center(turtles[req.to].c, turtles[req.to].r)
    const k = ease(Math.min(req.t / req.duration, 1))
    const x = req.from.x + (to.x - req.from.x) * k
    const y = req.from.y + (to.y - req.from.y) * k
    el.style.opacity = '1'
    el.style.transform = `translate3d(${x}px, ${y}px, 0) scale(${1 - 0.4 * k})`
  })
}

function step(now: number) {
  const dt = last ? Math.min((now - last) / 1000, 0.1) : 0
  last = now
  frame = requestAnimationFrame(step)
  if (!turtles.length) return
  update(dt)
  render()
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
  observer = new ResizeObserver(measure)
  // Only animate while on screen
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
  <div ref="root" class="build-turtle" aria-hidden="true">
    <template v-if="count">
      <svg class="defs" width="0" height="0">
        <defs>
          <linearGradient id="turtle-brand" x1="0" y1="0" x2="1" y2="1">
            <stop offset="0" stop-color="#d0488a" />
            <stop offset="1" stop-color="#22b6c8" />
          </linearGradient>
        </defs>
      </svg>
      <!-- Build requests in flight, one per margin: a small node tile like the ones in the animation -->
      <div v-for="side in 2" :key="'q' + side" :ref="(el) => (requestEls[side - 1] = el as HTMLElement)" class="request">
        <svg viewBox="-6 -6 12 12" width="12" height="12">
          <rect x="-4.5" y="-4.5" width="9" height="9" rx="2.2" fill="url(#turtle-brand)" />
          <circle r="1.6" fill="none" stroke="#fff" stroke-width="1.1" />
        </svg>
      </div>
      <div
        v-for="i in count"
        :key="'t' + i"
        :ref="(el) => (turtleEls[i - 1] = el as HTMLElement)"
        class="turtle"
        data-state="waiting"
      >
        <!-- Waiting: a slow listening ring; acknowledging: a quick pink flash -->
        <span class="ring" :style="{ '--delay': -i * 0.7 + 's' }" />
        <!-- Body, drawn heading right (0 deg) around its center -->
        <div class="body">
          <svg viewBox="-12 -12 24 24" width="24" height="24">
            <g fill="#93a1b6">
              <ellipse class="leg leg-a" cx="3.6" cy="-5.2" rx="2" ry="1.3" />
              <ellipse class="leg leg-b" cx="3.6" cy="5.2" rx="2" ry="1.3" />
              <ellipse class="leg leg-b" cx="-3.6" cy="-5.2" rx="2" ry="1.3" />
              <ellipse class="leg leg-a" cx="-3.6" cy="5.2" rx="2" ry="1.3" />
            </g>
            <path d="M -7 0 L -9.5 0" stroke="#93a1b6" stroke-width="1.6" stroke-linecap="round" />
            <circle cx="8.2" cy="0" r="2.6" fill="#93a1b6" />
            <ellipse class="shell" rx="7" ry="5.6" fill="url(#turtle-brand)" />
            <path d="M -3 -3 L 0 -1 L 3 -3 M -3 3 L 0 1 L 3 3 M 0 -1 L 0 1" stroke="#ffffff" stroke-opacity="0.45"
              stroke-width="0.8" fill="none" />
          </svg>
        </div>
      </div>
    </template>
  </div>
</template>

<style scoped>
.build-turtle {
  position: absolute;
  inset: 0;
  overflow: hidden;
  pointer-events: none;
}

.defs {
  position: absolute;
}

.turtle,
.request {
  position: absolute;
  top: 0;
  left: 0;
}

.body {
  position: absolute;
  top: -12px;
  left: -12px;
  width: 24px;
  height: 24px;
  transition: transform 0.25s ease;
}

.body svg,
.request svg {
  display: block;
}

.request {
  z-index: 1;
  margin: -6px 0 0 -6px;
  opacity: 0;
  transition: opacity 0.2s;
}

.ring {
  position: absolute;
  top: -13px;
  left: -13px;
  width: 26px;
  height: 26px;
  border: 1.5px solid var(--vp-c-brand-1);
  border-radius: 50%;
  opacity: 0;
}

.turtle[data-state='waiting'] .ring {
  animation: listen 2.2s ease-out var(--delay) infinite;
}

.turtle[data-state='ack'] .ring {
  border-color: #f35388;
  animation: ack 0.45s ease-out;
}

@keyframes listen {
  0% {
    transform: scale(0.6);
    opacity: 0.5;
  }
  70%,
  100% {
    transform: scale(1.5);
    opacity: 0;
  }
}

@keyframes ack {
  0% {
    transform: scale(0.5);
    opacity: 0.9;
  }
  100% {
    transform: scale(1.8);
    opacity: 0;
  }
}

.shell {
  stroke: var(--vp-c-bg);
}

/* Legs paddle only while walking */
.leg {
  transform-box: fill-box;
  transform-origin: center;
}

.turtle[data-state='moving'] .leg {
  animation: paddle 0.5s ease-in-out infinite alternate;
}

.turtle[data-state='moving'] .leg-b {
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
