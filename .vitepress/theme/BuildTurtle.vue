<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref } from 'vue'

// Easter egg: a tiny turtle in the side margin of the stage waits for a build request (a slow "listening" ring).
// A request flies in from the content, the turtle acknowledges it and walks a few turtlesim-like steps, then waits
// again. Movement snaps to an invisible 24 px lattice. The parent sets the size.
const PITCH = 24
const SPEED = 34 // px per second
const REQUEST_TIME = 1.1 // s the request takes to arrive
const ACK_TIME = 0.45 // s between arrival and the first step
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
// Moved directly in each frame with CSS transforms (no Vue re-render)
const turtleEl = ref<HTMLElement>()
const bodyEl = ref<HTMLElement>()
const requestEl = ref<HTMLElement>()
const visible = ref(false)

type State = 'waiting' | 'request' | 'ack' | 'moving'
let state: State = 'waiting'
let timer = 0 // s left in the current state (waiting, request, ack)
let stepsLeft = 0
let request = { x: 0, y: 0 } // where the current request starts

let cols = 0
let rows = 0
let rowMin = 1
let rowMax = 0
let leftMax = 0 // last column of the left margin
let rightMin = 0 // first column of the right margin
let contentLeft = 0 // px, relative to root
let contentRight = 0
let cell = { c: 0, r: 0 }
let dir = 0
let angle = 0 // deg, accumulated so turns always take the short way
let progress = 0
let last = 0
let frame = 0
let observer: ResizeObserver | undefined
let visibility: IntersectionObserver | undefined
let onScreen = false

const center = (c: number, r: number) => ({ x: c * PITCH + PITCH / 2, y: r * PITCH + PITCH / 2 })
const onLeft = () => cell.c <= leftMax
const inMargin = (c: number) => (c >= 1 && c <= leftMax) || (c >= rightMin && c < cols - 1)
const inside = (c: number, r: number) => inMargin(c) && r >= rowMin && r <= rowMax && (c <= leftMax) === onLeft()
const ease = (t: number) => (t < 0.5 ? 2 * t * t : 1 - (-2 * t + 2) ** 2 / 2)

function measure() {
  const el = root.value
  if (!el) return
  const box = el.getBoundingClientRect()
  cols = Math.floor(box.width / PITCH)
  rows = Math.floor(box.height / PITCH)
  // Stay clear of the faded top and bottom of the stage
  rowMin = 3
  rowMax = rows - 4
  leftMax = cols
  rightMin = cols
  const content = props.avoid ? el.closest('section')?.querySelector(props.avoid) : null
  if (content) {
    const c = content.getBoundingClientRect()
    contentLeft = c.left - box.left
    contentRight = c.right - box.left
    leftMax = Math.floor((contentLeft - PITCH) / PITCH) - 1
    rightMin = Math.ceil((contentRight + PITCH) / PITCH)
  }
  const fits = leftMax >= 3 && rowMax - rowMin > 3
  if (fits && !(inMargin(cell.c) && cell.r >= rowMin && cell.r <= rowMax)) {
    // Start in the left or right margin, looking toward the content where requests come from
    const leftSide = Math.random() < 0.5
    cell = {
      c: leftSide ? 1 + Math.floor(Math.random() * leftMax) : rightMin + Math.floor(Math.random() * (cols - 1 - rightMin)),
      r: rowMin + Math.floor(Math.random() * (rowMax - rowMin)),
    }
    dir = leftSide ? 0 : 2
    angle = dir * 90
    progress = 0
    wait()
  }
  visible.value = fits
}

function setState(next: State) {
  state = next
  if (turtleEl.value) turtleEl.value.dataset.state = next
  if (requestEl.value) requestEl.value.style.opacity = next === 'request' ? '1' : '0'
}

function wait() {
  timer = 3 + Math.random() * 4
  setState('waiting')
}

function sendRequest() {
  // From the edge of the content next to the turtle's margin, a little above or below it
  const t = center(cell.c, cell.r)
  request = { x: onLeft() ? contentLeft : contentRight, y: t.y + (Math.random() - 0.5) * 120 }
  timer = REQUEST_TIME
  setState('request')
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
  frame = requestAnimationFrame(step)
  if (!visible.value) return

  if (state === 'waiting') {
    timer -= dt
    if (timer <= 0) sendRequest()
  } else if (state === 'request') {
    timer -= dt
    const t = center(cell.c, cell.r)
    const k = ease(1 - Math.max(timer, 0) / REQUEST_TIME)
    if (requestEl.value) {
      const x = request.x + (t.x - request.x) * k
      const y = request.y + (t.y - request.y) * k
      requestEl.value.style.transform = `translate3d(${x}px, ${y}px, 0) scale(${1 - 0.4 * k})`
    }
    if (timer <= 0) {
      timer = ACK_TIME
      setState('ack')
    }
  } else if (state === 'ack') {
    timer -= dt
    if (timer <= 0) {
      stepsLeft = 4 + Math.floor(Math.random() * 6)
      chooseDirection()
      setState('moving')
    }
  } else {
    progress += (dt * SPEED) / PITCH
    while (progress >= 1) {
      progress -= 1
      cell = { c: cell.c + DIRS[dir][0], r: cell.r + DIRS[dir][1] }
      if (--stepsLeft <= 0) {
        progress = 0
        wait()
        break
      }
      chooseDirection()
    }
  }

  const a = center(cell.c, cell.r)
  const moving = state === 'moving'
  const x = a.x + (moving ? DIRS[dir][0] * PITCH * progress : 0)
  const y = a.y + (moving ? DIRS[dir][1] * PITCH * progress : 0)
  if (turtleEl.value) turtleEl.value.style.transform = `translate3d(${x}px, ${y}px, 0)`
  const turn = ((((dir * 90 - angle) % 360) + 540) % 360) - 180
  angle += turn
  if (bodyEl.value && bodyEl.value.dataset.angle !== String(angle)) {
    bodyEl.value.dataset.angle = String(angle)
    bodyEl.value.style.transform = `rotate(${angle}deg)`
  }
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
    <template v-if="visible">
      <!-- Build request: a small node tile like the ones in the animation -->
      <div ref="requestEl" class="request">
        <svg viewBox="-6 -6 12 12" width="12" height="12">
          <defs>
            <linearGradient id="turtle-request" x1="0" y1="0" x2="1" y2="1">
              <stop offset="0" stop-color="#d0488a" />
              <stop offset="1" stop-color="#22b6c8" />
            </linearGradient>
          </defs>
          <rect x="-4.5" y="-4.5" width="9" height="9" rx="2.2" fill="url(#turtle-request)" />
          <circle r="1.6" fill="none" stroke="#fff" stroke-width="1.1" />
        </svg>
      </div>
      <div ref="turtleEl" class="turtle" data-state="waiting">
        <!-- Waiting: a slow listening ring; acknowledging: a quick pink flash -->
        <span class="ring" />
        <!-- Body, drawn heading right (0 deg) around its center -->
        <div ref="bodyEl" class="body">
          <svg viewBox="-12 -12 24 24" width="24" height="24">
            <defs>
              <linearGradient id="turtle-shell" x1="0" y1="0" x2="1" y2="1">
                <stop offset="0" stop-color="#d0488a" />
                <stop offset="1" stop-color="#22b6c8" />
              </linearGradient>
            </defs>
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
  border: 1.5px solid #2fcce0;
  border-radius: 50%;
  opacity: 0;
}

.turtle[data-state='waiting'] .ring {
  animation: listen 2.2s ease-out infinite;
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
