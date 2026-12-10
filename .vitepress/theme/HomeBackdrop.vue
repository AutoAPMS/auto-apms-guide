<script setup lang="ts">
import SparkleGrid from './SparkleGrid.vue'
</script>

<template>
  <!-- Decoration behind the hero of the landing page: a fading dot grid and two drifting brand-colored lights -->
  <div class="home-backdrop" aria-hidden="true">
    <div class="grid" />
    <SparkleGrid :density="0.01" :edge="0.15" :clear="[0.5, 0.32, 0.36, 0.3]" />
    <div class="light light-pink" />
    <div class="light light-cyan" />
  </div>
</template>

<style scoped>
.home-backdrop {
  position: absolute;
  top: calc(var(--vp-nav-height) * -1);
  left: 0;
  right: 0;
  height: calc(100vh + var(--vp-nav-height));
  max-height: 1000px;
  z-index: -1;
  overflow: hidden;
  pointer-events: none;
}

.grid {
  position: absolute;
  inset: 0;
  background-image: radial-gradient(circle, rgba(60, 70, 90, 0.16) 1.2px, transparent 1.6px);
  background-size: 24px 24px;
  /* Only around the edges: clear behind the hero, fading out toward the bottom */
  mask-image:
    radial-gradient(ellipse 50% 62% at 50% 32%, transparent 55%, #000 100%),
    linear-gradient(180deg, #000 0%, #000 55%, transparent 95%);
  mask-composite: intersect;
  -webkit-mask-image:
    radial-gradient(ellipse 50% 62% at 50% 32%, transparent 55%, #000 100%),
    linear-gradient(180deg, #000 0%, #000 55%, transparent 95%);
  -webkit-mask-composite: source-in;
}

.dark .grid {
  background-image: radial-gradient(circle, rgba(255, 255, 255, 0.07) 1.2px, transparent 1.6px);
}

.light {
  position: absolute;
  width: 760px;
  height: 760px;
  margin: -120px 0 0 -120px;
  background: radial-gradient(closest-side, var(--c) 0%, transparent 100%);
  opacity: 0.2;
  animation: drift 18s ease-in-out infinite alternate;
}

.dark .light {
  opacity: 0.24;
}

.light-pink {
  --c: #f35388;
  top: -8%;
  left: -6%;
}

.light-cyan {
  --c: #1dcbe2;
  top: 22%;
  right: -8%;
  animation-delay: -9s;
}

@keyframes drift {
  from {
    transform: translate(0, 0) scale(1);
  }
  to {
    transform: translate(60px, 40px) scale(1.12);
  }
}

@media (prefers-reduced-motion: reduce) {
  .light {
    animation: none;
  }
}
</style>
