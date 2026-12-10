<script setup lang="ts">
import { withBase } from 'vitepress'
</script>

<template>
  <section class="home-showcase">
    <div class="container">
      <p class="eyebrow">How it works</p>
      <h2 class="title">From a request to a running behavior</h2>
      <p class="lead">
        A build handler turns each request into a behavior tree made of node plugins and nested behaviors.
        The executor runs it, and the leaves act through ROS 2.
      </p>
      <div class="frame">
        <img
          :src="withBase('/images/autoapms_demo.svg')"
          width="1200"
          height="430"
          alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior"
        />
      </div>
      <div class="links">
        <a class="link" :href="withBase('/concept/fundamentals')">Learn the concepts &rarr;</a>
        <a class="link" :href="withBase('/introduction/getting-started')">Get started &rarr;</a>
      </div>
    </div>
  </section>
</template>

<style scoped>
.home-showcase {
  padding: 8px 24px 56px;
}

@media (min-width: 640px) {
  .home-showcase {
    padding: 8px 48px 64px;
  }
}

@media (min-width: 960px) {
  .home-showcase {
    padding: 16px 64px 72px;
  }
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
  margin: 0;
  font-size: 13px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: var(--vp-c-brand-1);
}

.title {
  margin: 8px 0 0;
  font-size: 28px;
  font-weight: 700;
  line-height: 1.25;
  letter-spacing: -0.01em;
  color: var(--vp-c-text-1);
}

@media (min-width: 640px) {
  .title {
    font-size: 32px;
  }
}

.lead {
  margin: 12px auto 0;
  max-width: 640px;
  font-size: 16px;
  line-height: 1.6;
  color: var(--vp-c-text-2);
}

/* The animation has its own dark card; the frame adds a brand-colored glow behind it */
.frame {
  position: relative;
  margin: 36px auto 0;
  border-radius: 16px;
}

.frame::before {
  content: '';
  position: absolute;
  inset: 6% 4%;
  z-index: 0;
  border-radius: 50%;
  background: linear-gradient(120deg, #f35388 0%, #1dcbe2 100%);
  filter: blur(64px);
  opacity: 0.35;
  pointer-events: none;
}

.dark .frame::before {
  opacity: 0.3;
}

.frame img {
  position: relative;
  z-index: 1;
  display: block;
  width: 100%;
  height: auto;
  border-radius: 14px;
  border: 1px solid rgba(255, 255, 255, 0.08);
  box-shadow:
    0 1px 2px rgba(0, 0, 0, 0.2),
    0 24px 48px -12px rgba(0, 0, 0, 0.45);
}

.links {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 8px 28px;
  margin-top: 24px;
}

.link {
  font-size: 15px;
  font-weight: 600;
  color: var(--vp-c-brand-1);
  text-decoration: none;
  transition: color 0.25s;
}

.link:hover {
  color: var(--vp-c-brand-2);
}
</style>
