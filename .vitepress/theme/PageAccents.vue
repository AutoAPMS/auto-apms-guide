<script setup lang="ts">
import { useData } from 'vitepress'

const { frontmatter } = useData()
</script>

<template>
  <!-- A much reduced version of the landing page backdrop for all other pages: faint dot grid and brand lights at the top -->
  <div v-if="frontmatter.layout !== 'home'" class="page-accents" aria-hidden="true">
    <div class="grid" />
    <div class="light light-pink" />
    <div class="light light-cyan" />
  </div>
</template>

<style scoped>
.page-accents {
  position: absolute;
  top: 0;
  left: 0;
  right: 0;
  height: 520px;
  z-index: -1;
  overflow: hidden;
  pointer-events: none;
}

.grid {
  position: absolute;
  inset: 0;
  background-image: radial-gradient(circle, rgba(60, 70, 90, 0.1) 1.1px, transparent 1.5px);
  background-size: 24px 24px;
  mask-image: radial-gradient(ellipse 60% 70% at 60% 0%, #000 0%, transparent 100%);
  -webkit-mask-image: radial-gradient(ellipse 60% 70% at 60% 0%, #000 0%, transparent 100%);
}

.dark .grid {
  background-image: radial-gradient(circle, rgba(255, 255, 255, 0.045) 1.1px, transparent 1.5px);
}

.light {
  position: absolute;
  width: 420px;
  height: 420px;
  border-radius: 50%;
  filter: blur(120px);
  opacity: 0.07;
}

.dark .light {
  opacity: 0.09;
}

.light-pink {
  top: -260px;
  left: 30%;
  background: #f35388;
}

.light-cyan {
  top: -220px;
  right: -60px;
  background: #1dcbe2;
}
</style>
