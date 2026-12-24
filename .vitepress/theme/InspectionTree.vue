<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'

// Animates one run of the example tree on the page about behavior trees, in the style of autoapms_demo.svg. The slot
// holds the explanation as an ordered list. While a frame is shown, its list item with the number `step` stands out.
const ICONS = {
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
const nodes = [
  { name: 'Fallback', info: 'until one succeeds', icon: ICONS.fallback, x: 375, y: 48 },
  { name: 'Sequence', info: 'until one fails', icon: ICONS.sequence, x: 270, y: 140, parent: 0 },
  { name: 'ScriptCondition', info: 'battery > 0.3', icon: ICONS.battery, x: 60, y: 232, parent: 1 },
  { name: 'NavigateTo', info: 'machine', icon: ICONS.pin, x: 270, y: 232, parent: 1, custom: true },
  { name: 'RetryUntilSuccessful', info: '3 attempts', icon: ICONS.retry, x: 480, y: 232, parent: 1 },
  { name: 'TakePicture', info: '', icon: ICONS.camera, x: 480, y: 324, parent: 4, custom: true },
  { name: 'NavigateTo', info: 'charger', icon: ICONS.pin, x: 480, y: 140, parent: 0, custom: true },
]
const STATUS: Record<string, string> = { R: 'running', S: 'success', F: 'failure' }
const [START, MACHINE, CHARGER] = [190, 360, 100]

// `status` has one letter per node, in the order above. Finished nodes keep their last result, so that the whole run
// stays visible. The real tree resets them when their parent is finished.
const frames = [
  { step: 1, status: 'R------', robot: START, note: '', ms: 1500 },
  { step: 1, status: 'RR-----', robot: START, note: '', ms: 2000 },
  { step: 2, status: 'RRS----', robot: START, note: 'Battery 80 %', ms: 3500 },
  { step: 3, status: 'RRSR---', robot: MACHINE, note: '', ms: 4000 },
  { step: 3, status: 'RRSS---', robot: MACHINE, note: '', ms: 1500 },
  ...[1, 2, 3].flatMap((attempt) => [
    { step: 4, status: 'RRSSRR-', robot: MACHINE, note: `Attempt ${attempt}`, ms: 1100 },
    { step: 4, status: 'RRSSRF-', robot: MACHINE, note: `Attempt ${attempt}`, ms: 1100 },
  ]),
  { step: 5, status: 'RRSSFF-', robot: MACHINE, note: '', ms: 1500 },
  { step: 5, status: 'RFSSFF-', robot: MACHINE, note: '', ms: 1500 },
  { step: 5, status: 'RFSSFFR', robot: CHARGER, note: '', ms: 4000 },
  { step: 5, status: 'SFSSFFS', robot: CHARGER, note: '', ms: 4000 },
]

const index = ref(0)
const playing = ref(false)
const frame = computed(() => frames[index.value])
const status = (node: number) => STATUS[frame.value.status[node]] ?? ''
const line = (node: (typeof nodes)[number]) =>
  node.parent === undefined ? '' : `V${(nodes[node.parent].y + node.y) / 2} H${node.x} V${node.y}`
// The tick travels from the root to the running node furthest down
const tick = computed(() => {
  let path = ''
  let node: number | undefined = Math.max(...nodes.map((n, i) => (status(i) === 'running' ? i : 0)))
  for (; node; node = nodes[node].parent) path = line(nodes[node]) + path
  return path && `M${nodes[0].x},${nodes[0].y} ${path}`
})
let timer: ReturnType<typeof setTimeout> | undefined

function schedule() {
  clearTimeout(timer)
  if (!playing.value) return
  timer = setTimeout(() => {
    index.value = (index.value + 1) % frames.length
    schedule()
  }, frame.value.ms)
}

function toggle() {
  playing.value = !playing.value
  schedule()
}

onMounted(() => {
  if (!matchMedia('(prefers-reduced-motion: reduce)').matches) toggle()
})
onBeforeUnmount(() => clearTimeout(timer))
</script>

<template>
  <div class="run" :class="{ paused: !playing }" :data-step="frame.step">
    <div class="figure">
      <button type="button" :aria-label="playing ? 'Pause animation' : 'Play animation'" @click="toggle">
        <svg viewBox="0 0 24 24"><path :d="playing ? 'M9 6v12M15 6v12' : 'M8 5.5l10 6.5-10 6.5z'" /></svg>
      </button>
      <svg
        viewBox="0 0 700 380"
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
        <template v-for="(node, i) in nodes" :key="i">
          <path v-if="i" class="edge" :class="status(i)" :d="`M${nodes[node.parent!].x},${nodes[node.parent!].y} ${line(node)}`" />
        </template>
        <circle v-if="tick" :key="tick" class="tick" r="4.5" :style="{ offsetPath: `path('${tick}')` }" />
        <g v-for="(node, i) in nodes" :key="i" class="node" :class="status(i)" :transform="`translate(${node.x},${node.y})`">
          <rect class="base" x="-22" y="-22" width="44" height="44" rx="6" />
          <rect class="tile" :class="{ custom: node.custom }" x="-22" y="-22" width="44" height="44" rx="6" />
          <path class="icon" :d="node.icon" transform="scale(1.1) translate(-12,-12)" />
          <text class="name" x="33" y="-7">{{ node.name }}</text>
          <text class="info" x="33" y="10">{{ node.info }}</text>
          <text class="caps" x="33" :y="node.info ? 27 : 10">{{ status(i) }}</text>
        </g>
        <g class="scene">
          <path class="edge" d="M76,324 H384" />
          <circle cx="76" cy="324" r="4" />
          <circle cx="384" cy="324" r="4" />
          <path class="icon" :d="ICONS.charger" transform="translate(36,312)" />
          <path class="icon" :d="ICONS.machine" transform="translate(400,312)" />
          <text class="caps" x="48" y="360">Charger</text>
          <text class="caps" x="412" y="360">Machine</text>
          <g class="robot" :style="{ transform: `translate(${frame.robot}px, 324px)` }">
            <text class="caps" y="-24">{{ frame.note }}</text>
            <!-- The turtle of the landing page (BuildTurtle.vue) -->
            <g :transform="`scale(${frame.robot === CHARGER ? -1.7 : 1.7},1.7)`">
              <g fill="#93a1b6">
                <ellipse v-for="[x, y] in [[3.6, -5.2], [3.6, 5.2], [-3.6, -5.2], [-3.6, 5.2]]" :key="`${x},${y}`" :cx="x" :cy="y" rx="2" ry="1.3" />
                <circle cx="8.2" r="2.6" />
              </g>
              <ellipse rx="7" ry="5.6" fill="url(#inspection-accent)" stroke="#0b0f17" />
            </g>
          </g>
        </g>
      </svg>
    </div>
    <slot />
  </div>
</template>

<style scoped>
/* The same dark card in both appearances, like the other AutoAPMS graphics */
.figure {
  position: relative;
  margin: 24px 0;
  padding: 16px;
  border-radius: 12px;
  background: radial-gradient(circle, rgba(255, 255, 255, 0.06) 1px, transparent 1.5px) 0 0 / 24px 24px,
    linear-gradient(135deg, #0b0f17, #121a29);
  font-family: var(--autoapms-font-display);
}

@media (max-width: 639px) {
  .figure {
    margin-inline: -16px;
    padding: 8px;
  }
}

.figure > svg {
  display: block;
  width: 100%;
}

button {
  position: absolute;
  top: 12px;
  right: 12px;
  padding: 6px;
}

button svg {
  width: 20px;
}

svg path {
  fill: none;
  stroke: #7f8da6;
  stroke-width: 2;
  stroke-linecap: round;
  stroke-linejoin: round;
  transition: stroke 0.3s;
}

button:hover path {
  stroke: #ffffff;
}

.running {
  --c: #ffffff;
}

.success {
  --c: #2fcce0;
}

.failure {
  --c: #f35388;
}

svg .edge {
  stroke: #2c3953;
  stroke-width: 2.6;
}

svg .edge.running,
svg .edge.success,
svg .edge.failure {
  stroke: #445472;
}

.base {
  fill: #121a28;
}

.tile {
  fill: #121a28;
  stroke: var(--c, #445472);
  stroke-width: 2.6;
  transition: stroke 0.3s, fill-opacity 0.3s;
}

.tile.custom {
  fill: url(#inspection-accent);
  stroke: var(--c, transparent);
}

.node .tile.custom {
  fill-opacity: 0.45;
}

.node:is(.running, .success, .failure) .tile.custom {
  fill-opacity: 1;
}

.node:is(.running, .success, .failure) .icon,
.node .custom + .icon {
  stroke: #ffffff;
}

text {
  fill: #a3aec2;
}

.name {
  font-size: 17px;
  font-weight: 600;
  fill: #e6ebf3;
}

.info {
  font-size: 14px;
}

.caps {
  font-size: 12.5px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  fill: var(--c, #7f8da6);
}

.scene {
  text-anchor: middle;
}

.scene > circle {
  fill: #445472;
}

.robot {
  transition: transform 3s ease-in-out;
}

.robot .caps {
  fill: #e6ebf3;
}

.tick {
  fill: #2fcce0;
  filter: drop-shadow(0 0 4px #2fcce0);
  offset-rotate: 0deg;
  animation: tick 1.5s ease-in-out infinite;
}

.paused .tick {
  animation-play-state: paused;
}

@keyframes tick {
  80%,
  100% {
    offset-distance: 100%;
  }
}

.run :deep(li) {
  color: var(--vp-c-text-2);
  transition: color 0.3s;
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
  color: var(--vp-c-text-1);
}

.run[data-step='1'] :deep(li:nth-child(1)::marker),
.run[data-step='2'] :deep(li:nth-child(2)::marker),
.run[data-step='3'] :deep(li:nth-child(3)::marker),
.run[data-step='4'] :deep(li:nth-child(4)::marker),
.run[data-step='5'] :deep(li:nth-child(5)::marker) {
  color: var(--vp-c-brand-1);
}

@media (prefers-reduced-motion: reduce) {
  .tick {
    animation: none;
  }

  .robot {
    transition: none;
  }
}
</style>
