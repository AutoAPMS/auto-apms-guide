<script setup lang="ts">
import { withBase } from 'vitepress'
import BuildTurtle from './BuildTurtle.vue'

// autoapms_demo_stage.svg is autoapms_demo.svg (the README animation) without its background group (card fill, dot
// grid and edge bar). This section draws its own background across the full width, so the animation has no edges.
// autoapms_demo_stage_light.svg only differs in its colors. After changing the animation, create it again in
// src/public/images (white only remains on the tiles with the brand gradient):
//   sed -e 's/#93a1b6/#5d6a80/g; s/#7f8da6/#5d6a80/g; s/#445472/#94a1b6/g; s/#2c3953/#c9d1de/g; s/#2fcce0/#06859b/g' \
//       -e 's/#121a28/#f6f6f7/g; s/#111a28/#f6f6f7/g; s/#0f1622/#ffffff/g; s/#0d131e/#ffffff/g; s/#e2e8f0/#1b2434/g' \
//       -e 's/;#ffffff;/;#1b2434;/g; s/rx="9" fill="none" stroke="#ffffff"/rx="9" fill="none" stroke="#1b2434"/' \
//       autoapms_demo_stage.svg > autoapms_demo_stage_light.svg
</script>

<template>
  <section class="home-showcase">
    <div class="stage" aria-hidden="true">
      <div class="glow glow-pink" />
      <div class="glow glow-cyan" />
    </div>
    <div class="fx" aria-hidden="true">
      <BuildTurtle avoid=".container" />
    </div>
    <div class="container">
      <h2 class="title">One architecture for autonomy in distributed robotic systems</h2>
      <p class="lead">
        AutoAPMS makes robot behaviors <strong>easy to build</strong> and <strong>hard to break</strong>. You assemble
        them from reusable building blocks instead of writing everything from scratch, you can pause or stop them at any
        time, and fallback plans take over when something goes wrong.
      </p>
      <p class="lead">
        Deciding which behavior runs, running it and acting on the robot are separate parts that talk ROS 2, so each
        runs on any machine in the network: a companion computer, a ground station or one of several robots.
      </p>
      <!-- Only the visible one is loaded -->
      <img
        v-for="mode in ['dark', 'light']"
        :key="mode"
        class="animation"
        :class="`on-${mode}`"
        loading="lazy"
        :src="withBase(mode === 'dark' ? '/images/autoapms_demo_stage.svg' : '/images/autoapms_demo_stage_light.svg')"
        width="1200"
        height="430"
        alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior"
      />
      <ol class="layers">
        <li class="layer">
          <span class="layer-tag">Deliberate</span>
          <h3>Decide what to do</h3>
          <p>Requests reach build handlers, which choose and compose the behavior for the current situation.</p>
        </li>
        <li class="layer">
          <span class="layer-tag">Sequence</span>
          <h3>Run the procedure</h3>
          <p>Behavior executors tick behavior trees and offer them as ROS 2 actions to anyone in the network.</p>
        </li>
        <li class="layer">
          <span class="layer-tag">React</span>
          <h3>Act on the robot</h3>
          <p>Node plugins call actions, services and topics, e.g. of PX4, ros2_control or Nav2.</p>
        </li>
      </ol>
      <div class="links">
        <a class="link" :href="withBase('/concept/mission-architecture')">Mission architecture <span>&rarr;</span></a>
        <a class="link" :href="withBase('/concept/fundamentals')">Learn the concepts <span>&rarr;</span></a>
        <a class="link" :href="withBase('/introduction/getting-started')">Get started <span>&rarr;</span></a>
      </div>
    </div>
  </section>
</template>

<style scoped>
.home-showcase {
  --stage: var(--vp-c-bg);
  --text: var(--vp-c-text-1);
  --muted: var(--vp-c-text-2);
  --title: linear-gradient(120deg, #1b2434 30%, #5d6a80 100%);
  --strong: linear-gradient(120deg, #d92f6e, #06859b);
  --number: var(--vp-c-text-3);
  --button: var(--vp-c-bg);
  --button-border: var(--vp-c-divider);
  --glow: 0.16;
  position: relative;
  isolation: isolate;
  margin: 32px 0 24px;
  padding: 72px 24px 64px;
  overflow: hidden;
  color: var(--text);
}

.dark .home-showcase {
  --stage: var(--vp-c-bg-soft);
  --text: #e6ebf3;
  --muted: #a3aec2;
  --title: linear-gradient(120deg, #ffffff 30%, #b9c4d6 100%);
  --strong: linear-gradient(120deg, #f35388, #2fcce0);
  --number: rgba(255, 255, 255, 0.4);
  --button: rgba(255, 255, 255, 0.04);
  --button-border: rgba(255, 255, 255, 0.14);
  --glow: 0.24;
}

.dark .on-light,
html:not(.dark) .on-dark {
  display: none;
}

@media (min-width: 640px) {
  .home-showcase {
    padding: 88px 48px 72px;
  }
}

@media (min-width: 960px) {
  .home-showcase {
    padding: 96px 64px 80px;
  }
}

/* Fades in and out, so that the section has no edges */
.stage {
  position: absolute;
  inset: 0;
  z-index: -1;
  background: var(--stage);
  mask-image: linear-gradient(180deg, transparent 0%, #000 22%, #000 78%, transparent 100%);
  -webkit-mask-image: linear-gradient(180deg, transparent 0%, #000 22%, #000 78%, transparent 100%);
}

.fx {
  position: absolute;
  inset: 0;
  z-index: -1;
  pointer-events: none;
}


.glow {
  position: absolute;
  width: 60vw;
  max-width: 840px;
  aspect-ratio: 1;
  background: radial-gradient(closest-side, var(--c) 0%, transparent 100%);
  opacity: var(--glow);
}

.glow-pink {
  --c: #f35388;
  left: -20%;
  top: 0%;
}

.glow-cyan {
  --c: #1dcbe2;
  right: -20%;
  bottom: -20%;
}

.container {
  margin: 0 auto;
  max-width: 1152px;
  text-align: center;
}

.title {
  font-family: var(--autoapms-font-display);
}


.title {
  margin: 0;
  font-size: 30px;
  font-weight: 700;
  line-height: 1.2;
  letter-spacing: -0.01em;
  background: var(--title);
  -webkit-background-clip: text;
  background-clip: text;
  color: transparent;
}

@media (min-width: 640px) {
  .title {
    font-size: 38px;
  }
}

.lead {
  margin: 14px auto 0;
  max-width: 720px;
  font-size: 16px;
  line-height: 1.65;
  color: var(--muted);
}

.lead strong {
  font-family: var(--autoapms-font-display);
  font-weight: 700;
  background: var(--strong);
  -webkit-background-clip: text;
  background-clip: text;
  color: transparent;
}

.animation {
  display: block;
  width: 100%;
  height: auto;
  margin: 32px auto 0;
}

/* Phones: use the full width, the graphic has its own margins */
@media (max-width: 639px) {
  .animation {
    width: calc(100% + 40px);
    max-width: none;
    margin: 28px -20px 0;
  }
}

/* The three layers of the reference architecture, as on the Mission Architecture page */
.layers {
  display: grid;
  grid-template-columns: 1fr;
  gap: 20px 28px;
  margin: 36px auto 0;
  padding: 0;
  max-width: 1040px;
  list-style: none;
  counter-reset: layer;
  text-align: left;
}

@media (min-width: 760px) {
  .layers {
    grid-template-columns: repeat(3, 1fr);
  }
}

.layer {
  position: relative;
  padding: 6px 12px;
  counter-increment: layer;
}

.layer::before {
  content: '0' counter(layer);
  display: inline-block;
  margin-right: 10px;
  vertical-align: middle;
  font-family: var(--autoapms-font-display);
  font-size: 13px;
  font-weight: 600;
  color: var(--number);
}

.layer-tag {
  display: inline-block;
  vertical-align: middle;
  padding: 2px 10px;
  border-radius: 999px;
  font-family: var(--autoapms-font-display);
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: #ffffff;
  background: linear-gradient(120deg, #d0488a, #22b6c8);
}

.layer h3 {
  margin: 12px 0 0;
  font-family: var(--autoapms-font-display);
  font-size: 18px;
  font-weight: 700;
  color: var(--text);
}

.layer p {
  margin: 6px 0 0;
  font-size: 14px;
  line-height: 1.55;
  color: var(--muted);
}

.links {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 12px;
  margin-top: 28px;
}

.link {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 8px 18px;
  border: 1px solid var(--button-border);
  border-radius: 999px;
  background: var(--button);
  font-size: 14px;
  font-weight: 600;
  color: var(--text);
  text-decoration: none;
  transition: border-color 0.25s, background-color 0.25s;
}

.link span {
  color: var(--vp-c-brand-1);
  transition: transform 0.25s;
}

.link:hover {
  border-color: rgba(47, 204, 224, 0.6);
  background: rgba(47, 204, 224, 0.08);
}

.link:hover span {
  transform: translateX(3px);
}
</style>
