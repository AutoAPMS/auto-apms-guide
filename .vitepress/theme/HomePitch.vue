<script setup lang="ts">
import { withBase } from 'vitepress'

// Every claim here must hold for the current release: check the guide pages linked below and the core repository
const pillars = [
  {
    key: 'usability',
    eyebrow: 'Usability',
    title: 'Compose behaviors, not boilerplate',
    text: 'Describe what the robot does on a high level and reuse every building block across projects.',
    points: [
      'Behavior trees assembled from reusable node plugins and nested behaviors',
      'ROS 2 actions, services and topics registered as nodes in YAML, without writing code',
      'Trees, nodes and behaviors found by name through the ament index',
      'One CLI for everything: ros2 behavior list, show, run, send and set',
    ],
    link: { text: 'Why AutoAPMS?', href: '/introduction/why-autoapms' },
  },
  {
    key: 'robustness',
    eyebrow: 'Robustness',
    title: 'Behaviors that stay in control',
    text: 'Plan for what goes wrong and keep every running behavior observable and interruptible.',
    points: [
      'Wait and request timeouts on every ROS 2 interface node: an unreachable server fails, it does not hang',
      'Behaviors run as ROS 2 actions that can be paused, halted, resumed or terminated at any time',
      'Monitors trigger contingency handlers that resume the mission, or emergency handlers that end it',
      'Live monitoring of running trees with Groot2',
    ],
    link: { text: 'Mission architecture', href: '/concept/mission-architecture' },
  },
]
</script>

<template>
  <section class="home-pitch">
    <div class="container">
      <p class="eyebrow">Why AutoAPMS</p>
      <h2 class="title">Automated behaviors that are easy to build and hard to break</h2>
      <p class="lead">
        AutoAPMS takes care of the side quests of robot autonomy: structuring functionality, keeping it modular and
        defining what happens when something goes wrong. You focus on your application.
      </p>
      <div class="pillars">
        <article v-for="p in pillars" :key="p.key" class="pillar" :class="p.key">
          <div class="pillar-head">
            <span class="badge" aria-hidden="true">
              <svg v-if="p.key === 'usability'" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
                <rect x="3" y="3" width="7" height="7" rx="1.5" />
                <rect x="14" y="3" width="7" height="7" rx="1.5" />
                <rect x="3" y="14" width="7" height="7" rx="1.5" />
                <path d="M17.5 14v7M14 17.5h7" />
              </svg>
              <svg v-else viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">
                <path d="M12 3l7 3v5c0 4.5-3 8.5-7 10-4-1.5-7-5.5-7-10V6l7-3z" />
                <path d="M9 12l2 2 4-4" />
              </svg>
            </span>
            <span class="pillar-eyebrow">{{ p.eyebrow }}</span>
          </div>
          <h3 class="pillar-title">{{ p.title }}</h3>
          <p class="pillar-text">{{ p.text }}</p>
          <ul class="points">
            <li v-for="point in p.points" :key="point">{{ point }}</li>
          </ul>
          <a class="pillar-link" :href="withBase(p.link.href)">{{ p.link.text }} <span>&rarr;</span></a>
        </article>
      </div>
    </div>
  </section>
</template>

<style scoped>
.home-pitch {
  padding: 32px 24px 8px;
}

@media (min-width: 640px) {
  .home-pitch {
    padding: 40px 48px 8px;
  }
}

@media (min-width: 960px) {
  .home-pitch {
    padding: 48px 64px 8px;
  }
}

.container {
  margin: 0 auto;
  max-width: 1152px;
}

.eyebrow,
.title,
.pillar-eyebrow,
.pillar-title {
  font-family: var(--autoapms-font-display);
}

.eyebrow {
  margin: 0;
  text-align: center;
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.14em;
  text-transform: uppercase;
  background: linear-gradient(120deg, #f02a6c, #05b8cf);
  -webkit-background-clip: text;
  background-clip: text;
  color: transparent;
}

.title {
  margin: 12px auto 0;
  max-width: 760px;
  text-align: center;
  font-size: 28px;
  font-weight: 700;
  line-height: 1.2;
  letter-spacing: -0.01em;
  color: var(--vp-c-text-1);
}

@media (min-width: 640px) {
  .title {
    font-size: 36px;
  }
}

.lead {
  margin: 14px auto 0;
  max-width: 680px;
  text-align: center;
  font-size: 16px;
  line-height: 1.65;
  color: var(--vp-c-text-2);
}

.pillars {
  display: grid;
  grid-template-columns: 1fr;
  gap: 20px;
  margin-top: 40px;
}

@media (min-width: 860px) {
  .pillars {
    grid-template-columns: 1fr 1fr;
  }
}

.pillar {
  --accent: #05b8cf;
  position: relative;
  display: flex;
  flex-direction: column;
  padding: 28px 28px 24px;
  border: 1px solid var(--vp-c-divider);
  border-radius: 16px;
  background:
    radial-gradient(120% 80% at 0% 0%, color-mix(in srgb, var(--accent) 10%, transparent) 0%, transparent 60%),
    var(--vp-c-bg-soft);
  overflow: hidden;
}

.pillar.usability {
  --accent: #f02a6c;
}

/* Gradient hairline along the top edge of each card */
.pillar::before {
  content: '';
  position: absolute;
  top: 0;
  left: 24px;
  right: 24px;
  height: 1px;
  background: linear-gradient(90deg, transparent, var(--accent), transparent);
  opacity: 0.7;
}

.pillar-head {
  display: flex;
  align-items: center;
  gap: 12px;
}

.badge {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 40px;
  height: 40px;
  border-radius: 10px;
  color: var(--accent);
  background: color-mix(in srgb, var(--accent) 14%, transparent);
  border: 1px solid color-mix(in srgb, var(--accent) 35%, transparent);
}

.badge svg {
  width: 22px;
  height: 22px;
}

.pillar-eyebrow {
  font-size: 13px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: var(--accent);
}

.pillar-title {
  margin: 18px 0 0;
  font-size: 22px;
  font-weight: 700;
  line-height: 1.3;
  color: var(--vp-c-text-1);
}

.pillar-text {
  margin: 8px 0 0;
  font-size: 15px;
  line-height: 1.6;
  color: var(--vp-c-text-2);
}

.points {
  margin: 18px 0 0;
  padding: 0;
  list-style: none;
  display: grid;
  gap: 10px;
}

.points li {
  position: relative;
  padding-left: 26px;
  font-size: 14px;
  line-height: 1.55;
  color: var(--vp-c-text-1);
}

/* Check mark in the card's accent color */
.points li::before {
  content: '';
  position: absolute;
  left: 0;
  top: 3px;
  width: 16px;
  height: 16px;
  border-radius: 50%;
  background: color-mix(in srgb, var(--accent) 18%, transparent);
}

.points li::after {
  content: '';
  position: absolute;
  left: 5.5px;
  top: 6px;
  width: 4px;
  height: 7px;
  border: solid var(--accent);
  border-width: 0 2px 2px 0;
  transform: rotate(45deg);
}

.pillar-link {
  margin-top: auto;
  padding-top: 22px;
  font-size: 14px;
  font-weight: 600;
  color: var(--accent);
  text-decoration: none;
}

.pillar-link span {
  display: inline-block;
  transition: transform 0.25s;
}

.pillar-link:hover span {
  transform: translateX(3px);
}
</style>
