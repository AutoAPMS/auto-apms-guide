<script setup lang="ts">
import { withBase } from 'vitepress'
import GridTurtle from './GridTurtle.vue'
import SparkleGrid from './SparkleGrid.vue'

// autoapms_demo_stage.svg is autoapms_demo.svg (the README animation) without its background group (card fill, dot
// grid and edge bar). This section draws that background across the full width, so the animation has no edges.
</script>

<template>
  <section class="home-showcase">
    <div class="stage" aria-hidden="true">
      <div class="grid" />
      <div class="glow glow-pink" />
      <div class="glow glow-cyan" />
      <div class="line line-top" />
      <div class="line line-bottom" />
    </div>
    <div class="fx" aria-hidden="true">
      <SparkleGrid :density="0.012" :edge="0.22" :clear="[0.5, 0.52, 0.4, 0.5]" />
      <GridTurtle avoid=".container" />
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
      <img
        class="animation"
        :src="withBase('/images/autoapms_demo_stage.svg')"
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
/* The stage uses the animation's own colors in both appearances: its labels are drawn for a dark background */
.home-showcase {
  --stage-top: #0b0f17;
  --stage-bottom: #121a29;
  position: relative;
  isolation: isolate;
  margin: 32px 0 24px;
  padding: 72px 24px 64px;
  overflow: hidden;
  color: #e6ebf3;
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

.stage {
  position: absolute;
  inset: 0;
  z-index: -1;
  background: linear-gradient(180deg, var(--stage-top) 0%, var(--stage-bottom) 100%);
}

/* On the dark landing page the page itself is the stage color: fade the band in and out instead of showing edges */
.dark .stage {
  background: var(--stage-bottom);
  mask-image: linear-gradient(180deg, transparent 0%, #000 22%, #000 78%, transparent 100%);
  -webkit-mask-image: linear-gradient(180deg, transparent 0%, #000 22%, #000 78%, transparent 100%);
}

.fx {
  position: absolute;
  inset: 0;
  z-index: -1;
  pointer-events: none;
}

.grid {
  position: absolute;
  inset: 0;
  background-image: radial-gradient(circle, rgba(255, 255, 255, 0.075) 1.2px, transparent 1.6px);
  background-size: 24px 24px;
  background-position: 0 0;
  /* Only around the edges: clear behind the content, soft toward top and bottom */
  mask-image:
    radial-gradient(ellipse 50% 72% at 50% 52%, transparent 58%, #000 100%),
    linear-gradient(180deg, transparent 0%, #000 18%, #000 82%, transparent 100%);
  mask-composite: intersect;
  -webkit-mask-image:
    radial-gradient(ellipse 50% 72% at 50% 52%, transparent 58%, #000 100%),
    linear-gradient(180deg, transparent 0%, #000 18%, #000 82%, transparent 100%);
  -webkit-mask-composite: source-in;
}

.glow {
  position: absolute;
  width: 60vw;
  max-width: 840px;
  aspect-ratio: 1;
  background: radial-gradient(closest-side, var(--c) 0%, transparent 100%);
  opacity: 0.24;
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

.line {
  position: absolute;
  left: 0;
  right: 0;
  height: 1px;
  background: linear-gradient(90deg, transparent 0%, #d0488a 30%, #22b6c8 70%, transparent 100%);
  opacity: 0.55;
}

.line-top {
  top: 0;
}

.line-bottom {
  bottom: 0;
}

.dark .line {
  display: none;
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
  background: linear-gradient(120deg, #ffffff 30%, #b9c4d6 100%);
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
  color: #a3aec2;
}

.lead strong {
  font-family: var(--autoapms-font-display);
  font-weight: 700;
  background: linear-gradient(120deg, #f35388, #2fcce0);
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
  gap: 14px;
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
  padding: 18px 20px 20px;
  border: 1px solid rgba(255, 255, 255, 0.1);
  border-radius: 14px;
  background: rgba(255, 255, 255, 0.03);
  counter-increment: layer;
}

.layer::after {
  content: '0' counter(layer);
  position: absolute;
  top: 14px;
  right: 18px;
  font-family: var(--autoapms-font-display);
  font-size: 13px;
  font-weight: 600;
  color: rgba(255, 255, 255, 0.25);
}

.layer-tag {
  display: inline-block;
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
  color: #e6ebf3;
}

.layer p {
  margin: 6px 0 0;
  font-size: 14px;
  line-height: 1.55;
  color: #a3aec2;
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
  border: 1px solid rgba(255, 255, 255, 0.14);
  border-radius: 999px;
  background: rgba(255, 255, 255, 0.04);
  font-size: 14px;
  font-weight: 600;
  color: #e6ebf3;
  text-decoration: none;
  transition: border-color 0.25s, background-color 0.25s;
}

.link span {
  color: #2fcce0;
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
