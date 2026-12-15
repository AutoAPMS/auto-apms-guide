<script setup lang="ts">
import { useData, withBase } from 'vitepress'

const { frontmatter } = useData()
const year = new Date().getFullYear()

const columns = [
  {
    title: 'Documentation',
    links: [
      { text: 'About', href: '/introduction/about' },
      { text: 'Getting Started', href: '/introduction/getting-started' },
      { text: 'Fundamentals', href: '/concept/fundamentals' },
      { text: 'Mission Architecture', href: '/concept/mission-architecture' },
      { text: 'Node Reference', href: '/reference/behavior-tree-nodes' },
      { text: 'API Documentation', href: 'https://autoapms.github.io/auto-apms' },
    ],
  },
  {
    title: 'Integrations',
    links: [
      { text: 'PX4 Autopilot', href: '/integration/px4' },
      { text: 'ros2_control', href: '/integration/ros2-control' },
      { text: 'Nav2', href: '/integration/nav2' },
      { text: 'Simulation Sandbox', href: '/integration/simulation' },
      { text: 'AutoAPMS Studio', href: 'https://autoapms.github.io/auto_apms_studio/docs/' },
    ],
  },
  {
    title: 'Project',
    links: [
      { text: 'GitHub', href: 'https://github.com/AutoAPMS' },
      { text: 'Report an Issue', href: 'https://github.com/AutoAPMS/auto-apms/issues' },
      { text: 'ROS Index', href: 'https://index.ros.org/r/autoapms/' },
      { text: 'Cite (Zenodo DOI)', href: 'https://doi.org/10.5281/zenodo.14790307' },
      { text: 'Edit this Guide', href: 'https://github.com/AutoAPMS/auto-apms-guide' },
    ],
  },
]

// Funding acknowledgements as in the README of the core repository
const funders = [
  { name: 'Technical University of Darmstadt', href: 'https://www.tu-darmstadt.de/', src: '/images/funding/tu_darmstadt.svg', h: 46 },
  { name: 'emergenCITY', href: 'https://www.emergencity.de/', src: '/images/funding/emergencity.svg', h: 30 },
  { name: 'LOEWE', href: 'https://wissenschaft.hessen.de/forschen/forschungsfoerderprogramm-loewe', src: '/images/funding/loewe.svg', h: 34 },
  { name: 'Hessian Drone Competence Centre (HDKZ)', href: 'https://drohnenkompetenzzentrum.org/', src: '/images/funding/hdkz.svg', h: 30 },
  { name: 'Co-funded by the European Union', href: 'https://ec.europa.eu/regional_policy/funding/erdf_en', src: '/images/funding/eu_cofunded.png', h: 30 },
  { name: 'Hessian Ministry of Digitalisation and Innovation', href: 'https://digitales.hessen.de/', src: '/images/funding/hessen_digitales.svg', h: 38 },
]

const isExternal = (href: string) => href.startsWith('http')
const resolve = (href: string) => (isExternal(href) ? href : withBase(href))
</script>

<template>
  <footer v-if="frontmatter.layout === 'home'" class="home-footer">
    <div class="glow" aria-hidden="true" />
    <div class="container">
      <div class="top">
        <div class="brand">
          <a class="brand-link" :href="withBase('/')">
            <img :src="withBase('/logo/autoapms_icon.svg')" alt="" width="36" height="36" />
            <span>AutoAPMS</span>
          </a>
          <p class="tagline">
            Automated Action Planning and Management System. Streamlining behaviors in ROS 2.
          </p>
          <p class="made">Created with <span class="heart" aria-label="love">❤️</span> in Darmstadt, Germany</p>
        </div>
        <nav v-for="col in columns" :key="col.title" class="col" :aria-label="col.title">
          <h4>{{ col.title }}</h4>
          <ul>
            <li v-for="l in col.links" :key="l.text">
              <a
                :href="resolve(l.href)"
                :target="isExternal(l.href) ? '_blank' : undefined"
                :rel="isExternal(l.href) ? 'noreferrer' : undefined"
              >{{ l.text }}<svg v-if="isExternal(l.href)" class="ext" viewBox="0 0 12 12" aria-hidden="true"><path d="M4 3h5v5M9 3L3 9" fill="none" stroke="currentColor" stroke-width="1.4" stroke-linecap="round" stroke-linejoin="round" /></svg></a>
            </li>
          </ul>
        </nav>
      </div>

      <div class="funding">
        <p class="funding-title">Funded by</p>
        <div class="logos">
          <a v-for="f in funders" :key="f.name" :href="f.href" target="_blank" rel="noreferrer" :title="f.name">
            <img :src="withBase(f.src)" :alt="f.name" :style="{ height: f.h + 'px' }" loading="lazy" />
          </a>
        </div>
      </div>

      <div class="bottom">
        <span>Copyright © 2024–{{ year }} Robin Müller</span>
        <span class="sep" aria-hidden="true">·</span>
        <span>Released under the
          <a href="https://github.com/AutoAPMS/auto-apms/blob/master/LICENSE" target="_blank" rel="noreferrer">Apache-2.0 License</a></span>
        <span class="sep" aria-hidden="true">·</span>
        <span>Built on <a href="https://github.com/BehaviorTree/BehaviorTree.CPP" target="_blank" rel="noreferrer">BehaviorTree.CPP</a>
          and <a href="https://ros.org" target="_blank" rel="noreferrer">ROS 2</a></span>
      </div>
    </div>
  </footer>
</template>

<style scoped>
.home-footer {
  position: relative;
  isolation: isolate;
  overflow: hidden;
  margin-top: 0;
  padding: 56px 24px 28px;
  border-top: 1px solid var(--vp-c-divider);
  background: var(--vp-c-bg-alt);
}

@media (min-width: 640px) {
  .home-footer {
    padding: 64px 48px 32px;
  }
}

@media (min-width: 960px) {
  .home-footer {
    padding: 72px 64px 32px;
  }
}

/* Gradient hairline on top and a faint brand light, like the stage of the landing page */
.home-footer::before {
  content: '';
  position: absolute;
  top: -1px;
  left: 0;
  right: 0;
  height: 1px;
  background: linear-gradient(90deg, transparent 0%, #d0488a 30%, #22b6c8 70%, transparent 100%);
  opacity: 0.6;
}

.glow {
  position: absolute;
  z-index: -1;
  top: -240px;
  left: 50%;
  width: 960px;
  height: 600px;
  transform: translateX(-50%);
  background:
    radial-gradient(closest-side at 35% 50%, #f35388 0%, transparent 100%),
    radial-gradient(closest-side at 65% 50%, #1dcbe2 0%, transparent 100%);
  opacity: 0.1;
  pointer-events: none;
}

.container {
  margin: 0 auto;
  max-width: 1152px;
}

.top {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 32px 24px;
}

.brand {
  grid-column: 1 / -1;
}

@media (min-width: 640px) {
  .top {
    grid-template-columns: repeat(3, 1fr);
  }
}

@media (min-width: 960px) {
  .top {
    grid-template-columns: 1.6fr repeat(3, 1fr);
  }

  .brand {
    grid-column: auto;
  }
}

.brand-link {
  display: inline-flex;
  align-items: center;
  gap: 10px;
  font-family: var(--autoapms-font-display);
  font-size: 22px;
  font-weight: 700;
  color: var(--vp-c-text-1);
  text-decoration: none;
}

.tagline {
  margin: 14px 0 0;
  max-width: 320px;
  font-size: 14px;
  line-height: 1.6;
  color: var(--vp-c-text-2);
}

.made {
  margin: 16px 0 0;
  font-size: 14px;
  font-weight: 500;
  color: var(--vp-c-text-1);
}

.heart {
  display: inline-block;
  animation: beat 2.4s ease-in-out infinite;
}

@keyframes beat {
  0%, 30%, 100% { transform: scale(1); }
  10% { transform: scale(1.18); }
  20% { transform: scale(0.96); }
}

@media (prefers-reduced-motion: reduce) {
  .heart {
    animation: none;
  }
}

.col h4 {
  margin: 0 0 14px;
  font-family: var(--autoapms-font-display);
  font-size: 13px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: var(--vp-c-text-1);
}

.col ul {
  margin: 0;
  padding: 0;
  list-style: none;
  display: grid;
  gap: 9px;
}

.col a {
  font-size: 14px;
  color: var(--vp-c-text-2);
  text-decoration: none;
  transition: color 0.2s;
}

.col a:hover {
  color: var(--vp-c-brand-1);
}

.ext {
  display: inline-block;
  width: 10px;
  height: 10px;
  margin-left: 4px;
  vertical-align: 0;
  opacity: 0.6;
}

/* Funder logos are colored for light backgrounds, so they sit on a light panel in both appearances */
.funding {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 16px 28px;
  margin-top: 48px;
  padding: 18px 24px;
  border-radius: 14px;
  background: #ffffff;
  border: 1px solid var(--vp-c-divider);
}

.dark .funding {
  background: #eef1f6;
  border-color: transparent;
}

.funding-title {
  margin: 0;
  font-family: var(--autoapms-font-display);
  font-size: 12px;
  font-weight: 600;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: #4b5568;
}

.logos {
  display: flex;
  flex: 1;
  flex-wrap: wrap;
  align-items: center;
  justify-content: space-around;
  gap: 16px 32px;
}

.logos a {
  display: inline-flex;
  opacity: 0.85;
  transition: opacity 0.2s;
}

.logos a:hover {
  opacity: 1;
}

.logos img {
  width: auto;
  max-width: 200px;
}

.bottom {
  display: flex;
  flex-wrap: wrap;
  justify-content: center;
  gap: 6px 10px;
  margin-top: 28px;
  padding-top: 20px;
  border-top: 1px solid var(--vp-c-divider);
  font-size: 13px;
  color: var(--vp-c-text-3);
  text-align: center;
}

.bottom a {
  color: var(--vp-c-text-2);
  text-decoration: none;
}

.bottom a:hover {
  color: var(--vp-c-brand-1);
}

.sep {
  opacity: 0.6;
}

@media (max-width: 639px) {
  .funding {
    flex-direction: column;
    align-items: stretch;
    text-align: center;
  }

  .logos {
    justify-content: center;
    gap: 18px 24px;
  }

  .logos img {
    max-width: 130px;
  }

  .sep {
    display: none;
  }

  .bottom {
    flex-direction: column;
  }
}
</style>
