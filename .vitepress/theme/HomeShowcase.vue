<script setup lang="ts">
import { withBase } from 'vitepress'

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
    <div class="container">
      <p class="eyebrow">How it works</p>
      <h2 class="title">From a request to a running behavior</h2>
      <p class="lead">
        A build handler turns each request into a behavior tree made of node plugins and nested behaviors.
        The executor runs it, and the leaves act through ROS 2.
      </p>
      <img
        class="animation"
        :src="withBase('/images/autoapms_demo_stage.svg')"
        width="1200"
        height="430"
        alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior"
      />
      <div class="links">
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
  margin: 24px 0 64px;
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

.grid {
  position: absolute;
  inset: 0;
  background-image: radial-gradient(circle, rgba(255, 255, 255, 0.075) 1.2px, transparent 1.6px);
  background-size: 24px 24px;
  background-position: center;
  mask-image: radial-gradient(ellipse 70% 75% at 50% 55%, #000 30%, transparent 100%);
  -webkit-mask-image: radial-gradient(ellipse 70% 75% at 50% 55%, #000 30%, transparent 100%);
}

.glow {
  position: absolute;
  width: 46vw;
  max-width: 640px;
  aspect-ratio: 1;
  border-radius: 50%;
  filter: blur(90px);
  opacity: 0.22;
}

.glow-pink {
  left: -12%;
  top: 10%;
  background: #f35388;
}

.glow-cyan {
  right: -12%;
  bottom: -10%;
  background: #1dcbe2;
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

.eyebrow,
.title {
  font-family: var(--autoapms-font-display);
}

.eyebrow {
  display: inline-block;
  margin: 0;
  padding: 4px 12px;
  border: 1px solid rgba(255, 255, 255, 0.12);
  border-radius: 999px;
  background: rgba(255, 255, 255, 0.04);
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.14em;
  text-transform: uppercase;
  color: #2fcce0;
}

.title {
  margin: 16px 0 0;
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
  max-width: 640px;
  font-size: 16px;
  line-height: 1.65;
  color: #a3aec2;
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
