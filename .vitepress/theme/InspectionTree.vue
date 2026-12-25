<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'

// Animates one run of the example tree on the page about behavior trees, in the style of autoapms_demo_stage.svg. The slot
// holds the explanation as an ordered list. The list item with the number of the current step stands out.
const ICONS = {
  root: 'M9 4h6v5H9zM3 15h6v5H3zM15 15h6v5h-6zM12 9v3M6 15v-3h12v3',
  fallback: 'M8.5 8.5a3.5 3.5 0 1 1 5.2 3.1c-1.1.6-1.7 1.3-1.7 2.4M12 18v.01',
  sequence: 'M5 12h14M13 6l6 6-6 6',
  battery: 'M4 8h13v8H4zM20 11v2M7.5 11v2M10.5 11v2',
  pin: 'M12 21s-6.5-6.2-6.5-11a6.5 6.5 0 0 1 13 0c0 4.8-6.5 11-6.5 11zM12 12.3a2.3 2.3 0 1 0 0-4.6 2.3 2.3 0 0 0 0 4.6z',
  retry: 'M19 12a7 7 0 1 1-2-4.9M17.5 3v4.5H13',
  camera: 'M4 8h3.5L9 5.5h6L16.5 8H20v11H4zM12 16.2a3 3 0 1 0 0-6 3 3 0 0 0 0 6z',
  charger: 'M13 3L6 13.5h5L10.5 21 18 10.5h-5.5z',
  machine:
    'M12 18.5a6.5 6.5 0 1 0 0-13 6.5 6.5 0 0 0 0 13zM12 14.5a2.5 2.5 0 1 0 0-5 2.5 2.5 0 0 0 0 5zM18.5 12H21M3 12h2.5M12 3v2.5M12 18.5V21M16.6 7.4l1.8-1.8M5.6 18.4l1.8-1.8M16.6 16.6l1.8 1.8M5.6 5.6l1.8 1.8',
}
interface Node {
  name: string
  info?: string
  icon: string
  x: number
  y: number
  parent?: string
  custom?: boolean
}
const nodes: Record<string, Node> = {
  T: { name: 'Root', icon: ICONS.root, x: 375, y: 44 },
  F: { name: 'Fallback', info: 'until one succeeds', icon: ICONS.fallback, x: 375, y: 130, parent: 'T' },
  S: { name: 'Sequence', info: 'until one fails', icon: ICONS.sequence, x: 270, y: 216, parent: 'F' },
  B: { name: 'ScriptCondition', info: 'battery > 0.3', icon: ICONS.battery, x: 60, y: 302, parent: 'S' },
  M: { name: 'NavigateTo', info: 'machine', icon: ICONS.pin, x: 270, y: 302, parent: 'S', custom: true },
  R: { name: 'RetryUntilSuccessful', info: '3 attempts', icon: ICONS.retry, x: 480, y: 302, parent: 'S' },
  P: { name: 'TakePicture', icon: ICONS.camera, x: 480, y: 388, parent: 'R', custom: true },
  C: { name: 'NavigateTo', info: 'charger', icon: ICONS.pin, x: 480, y: 216, parent: 'F', custom: true },
}

// The nodes that each tick visits on its way from the root and back. `M=r3` means that M is running from now on, and
// that this belongs to step 3. A status only changes where the tick is, as in the real tree. Unlike there, finished
// nodes keep their last result, so that the whole run stays visible.
const ticks = [
  'T F=r1 S=r1 B=s2 S M=r3 S F',
  'T F S M S F',
  'T F S M=s3 S R=r4 P=f4 R S F',
  'T F S R P=f4 R S F',
  'T F S R P=f4 R=f5 S=f5 F C=r5 F',
  'T F C F',
  'T F C=s5 F=s5',
]
const STATUS: Record<string, string> = { r: 'running', s: 'success', f: 'failure' }
const visits = ticks.flatMap((tick, i) =>
  tick.split(' ').map((visit) => ({ node: visit[0], status: STATUS[visit[2]], step: Number(visit[3]), tick: i + 1 })),
)

// The tick stops at the root and where something changes. It passes all other nodes without stopping
const stops = visits.flatMap((visit, i) => (visit.status || visit.node === 'T' ? [i] : []))

const index = ref(0) // of the current stop
const playing = ref(false)
const state = computed(() => {
  const status: Record<string, string> = {}
  let step = 1
  for (const visit of visits.slice(0, stops[index.value] + 1)) {
    if (visit.status) status[visit.node] = visit.status
    step = visit.step || step
  }
  const { node, tick } = visits[stops[index.value]]
  const note = step < 3 ? 'Battery 80 %' : step === 4 ? `Attempt ${tick - 2}` : ''
  return { node, tick, status, step, note, way: status.C ? 'to-charger' : status.M ? 'to-machine' : '' }
})

const line = (way: Node[]) =>
  way.map((to, i) => (i ? `V${(way[i - 1].y + to.y) / 2} H${to.x} V${to.y}` : `M${to.x},${to.y}`)).join(' ')
const SPEED = 0.35 // of the dot, in units of the viewBox per ms
const dot = computed(() => {
  const end = stops[index.value + 1] ?? visits.length
  const way = [...visits, visits[0]].slice(stops[index.value], end + 1).map((visit) => nodes[visit.node])
  const length = way.reduce((sum, to, i) => sum + (i && Math.abs(to.x - way[i - 1].x) + Math.abs(to.y - way[i - 1].y)), 0)
  return {
    offsetPath: `path('${line(way)}')`,
    animationDelay: end === visits.length ? '4s' : '1s',
    animationDuration: `${length / SPEED}ms`,
  }
})

onMounted(() => {
  playing.value = !matchMedia('(prefers-reduced-motion: reduce)').matches
})
</script>

<template>
  <div class="run" :class="{ paused: !playing }" :data-step="state.step">
    <div class="figure">
      <button type="button" :aria-label="playing ? 'Pause animation' : 'Play animation'" @click="playing = !playing">
        <svg viewBox="0 0 24 24"><path :d="playing ? 'M9 6v12M15 6v12' : 'M8 5.5l10 6.5-10 6.5z'" /></svg>
      </button>
      <svg
        viewBox="15 10 685 424"
        role="img"
        aria-label="Behavior tree of the inspection robot. The Fallback at the top has two children: a Sequence and the action NavigateTo charger. The Sequence has three children: the condition battery > 0.3, the action NavigateTo machine and the decorator RetryUntilSuccessful, which contains the action TakePicture."
      >
        <defs>
          <linearGradient id="inspection-accent" x1="0" y1="0" x2="1" y2="1">
            <stop offset="0" stop-color="#d0488a" />
            <stop offset="1" stop-color="#22b6c8" />
          </linearGradient>
        </defs>
        <g v-for="(label, i) in ['Built in', 'Your code']" :key="label" :transform="`translate(26,${28 + i * 28})`">
          <rect class="tile" :class="{ custom: i }" x="-9" y="-9" width="18" height="18" rx="3" />
          <text class="caps" x="20" y="4.5">{{ label }}</text>
        </g>
        <template v-for="(node, id) in nodes" :key="id">
          <path v-if="node.parent" class="edge" :class="state.status[id]" :d="line([nodes[node.parent], node])" />
        </template>
        <circle :key="index" class="dot" r="4.5" :style="dot" @animationend="index = (index + 1) % stops.length" />
        <g
          v-for="(node, id) in nodes"
          :key="id"
          class="node"
          :class="[state.status[id], { ticked: state.node === id }]"
          :transform="`translate(${node.x},${node.y})`"
        >
          <rect class="base" x="-22" y="-22" width="44" height="44" rx="6" />
          <rect class="tile" :class="{ custom: node.custom }" x="-22" y="-22" width="44" height="44" rx="6" />
          <path class="icon" :d="node.icon" transform="scale(1.1) translate(-12,-12)" />
          <text class="name" x="33" y="-7">{{ node.name }}</text>
          <text v-if="node.info" class="info" x="33" y="10">{{ node.info }}</text>
          <text class="caps" x="33" :y="node.info ? 27 : 10">{{ id === 'T' ? `Tick ${state.tick}` : state.status[id] }}</text>
        </g>
        <g class="scene">
          <path class="edge" d="M76,388 H384" />
          <circle cx="76" cy="388" r="4" />
          <circle cx="384" cy="388" r="4" />
          <path class="icon" :d="ICONS.charger" transform="translate(36,376)" />
          <path class="icon" :d="ICONS.machine" transform="translate(400,376)" />
          <text class="caps" x="48" y="424">Charger</text>
          <text class="caps" x="412" y="424">Machine</text>
          <g class="robot" :class="state.way">
            <text class="caps" y="-24">{{ state.note }}</text>
            <!-- The turtle of the landing page (BuildTurtle.vue) -->
            <g :transform="`scale(${state.status.C ? -1.7 : 1.7},1.7)`">
              <g fill="#93a1b6">
                <ellipse v-for="[x, y] in [[3.6, -5.2], [3.6, 5.2], [-3.6, -5.2], [-3.6, 5.2]]" :key="`${x},${y}`" :cx="x" :cy="y" rx="2" ry="1.3" />
                <circle cx="8.2" r="2.6" />
              </g>
              <ellipse rx="7" ry="5.6" class="shell" fill="url(#inspection-accent)" />
            </g>
          </g>
        </g>
      </svg>
    </div>
    <slot />
  </div>
</template>

<style scoped>
.run {
  --text: var(--vp-c-text-1);
  --muted: #5d6a80;
  --line: #d3dae5;
  --line-active: #94a1b6;
  --running: #1b2434;
  --success: #06859b;
  --failure: #cf2766;
  --idle-opacity: 0.6;
}

.dark .run {
  --text: #e6ebf3;
  --muted: #93a0b7;
  --line: #2c3953;
  --line-active: #445472;
  --running: #ffffff;
  --success: #2fcce0;
  --failure: #f35388;
  --idle-opacity: 0.45;
}

.figure {
  position: relative;
  margin: 24px 0;
  font-family: var(--autoapms-font-display);
}

@media (max-width: 639px) {
  .figure {
    margin-inline: -16px;
  }
}

.figure > svg {
  display: block;
  width: 100%;
  overflow: visible;
}

button {
  position: absolute;
  top: 0;
  right: 0;
  padding: 6px;
}

button svg {
  width: 20px;
}

svg path {
  fill: none;
  stroke: var(--muted);
  stroke-width: 2;
  stroke-linecap: round;
  stroke-linejoin: round;
  transition: stroke 0.3s;
}

button:hover path {
  stroke: var(--running);
}

.running {
  --c: var(--running);
}

.success {
  --c: var(--success);
}

.failure {
  --c: var(--failure);
}

svg .edge {
  stroke: var(--line);
  stroke-width: 2.6;
}

svg .edge.running,
svg .edge.success,
svg .edge.failure {
  stroke: var(--line-active);
}

.base {
  fill: var(--vp-c-bg);
}

.tile {
  fill: var(--vp-c-bg-soft);
  stroke: var(--c, var(--line-active));
  stroke-width: 2.6;
  transition: stroke 0.3s, fill-opacity 0.3s;
}

.tile.custom {
  fill: url(#inspection-accent);
  stroke: var(--c, transparent);
}

.node .tile.custom {
  fill-opacity: var(--idle-opacity);
}

.node:is(.running, .success, .failure) .tile.custom {
  fill-opacity: 1;
}

.node:is(.running, .success, .failure) .icon {
  stroke: var(--running);
}

.node .custom + .icon {
  stroke: #ffffff;
}

text {
  fill: var(--muted);
}

.name {
  font-size: 17px;
  font-weight: 600;
  fill: var(--text);
}

.info {
  font-size: 14px;
}

.caps {
  font-size: 12.5px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  fill: var(--c, var(--muted));
}

.scene {
  text-anchor: middle;
}

.scene > circle {
  fill: var(--line-active);
}

/* The robot moves on its own, independent of the ticks */
.robot {
  transform: translate(190px, 388px);
  animation: 5s ease-in-out forwards;
}

.robot.to-machine {
  animation-name: to-machine;
}

.robot.to-charger {
  animation-name: to-charger;
}

@keyframes to-machine {
  to {
    transform: translate(360px, 388px);
  }
}

@keyframes to-charger {
  from {
    transform: translate(360px, 388px);
  }
  to {
    transform: translate(100px, 388px);
  }
}

.shell {
  stroke: var(--vp-c-bg);
}

.robot .caps {
  fill: var(--text);
}

.dot {
  fill: var(--success);
  filter: drop-shadow(0 0 4px var(--success));
  offset-rotate: 0deg;
  animation: move linear both;
}

@keyframes move {
  from {
    offset-distance: 0%;
  }
  to {
    offset-distance: 100%;
  }
}

.ticked .base {
  animation: glow 1s;
}

@keyframes glow {
  0%,
  90% {
    filter: drop-shadow(0 0 6px var(--success));
  }
}

.paused :is(.dot, .robot, .base) {
  animation-play-state: paused;
}

/* Only the current step stands out. When paused, the others are easier to read */
.run :deep(li) {
  opacity: 0.35;
  transition: opacity 0.3s;
}

.run.paused :deep(li) {
  opacity: 0.75;
}

.run :deep(li::marker) {
  font-family: var(--autoapms-font-display);
  font-weight: 700;
}

.run[data-step='1'] :deep(li:nth-child(1)),
.run[data-step='2'] :deep(li:nth-child(2)),
.run[data-step='3'] :deep(li:nth-child(3)),
.run[data-step='4'] :deep(li:nth-child(4)),
.run[data-step='5'] :deep(li:nth-child(5)) {
  opacity: 1;
}

.run[data-step='1'] :deep(li:nth-child(1)::marker),
.run[data-step='2'] :deep(li:nth-child(2)::marker),
.run[data-step='3'] :deep(li:nth-child(3)::marker),
.run[data-step='4'] :deep(li:nth-child(4)::marker),
.run[data-step='5'] :deep(li:nth-child(5)::marker) {
  color: var(--vp-c-brand-1);
}
</style>
