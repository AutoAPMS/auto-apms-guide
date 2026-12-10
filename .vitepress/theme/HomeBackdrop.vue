<script setup lang="ts">
</script>

<template>
  <!-- Decoration behind the hero of the landing page: two drifting brand-colored lights -->
  <div class="home-backdrop" aria-hidden="true">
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
