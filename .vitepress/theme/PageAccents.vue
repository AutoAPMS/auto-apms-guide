<script setup lang="ts">
import { useData } from 'vitepress'

const { frontmatter } = useData()
</script>

<template>
  <!-- A much reduced version of the landing page backdrop for all other pages: brand lights at the top -->
  <div v-if="frontmatter.layout !== 'home'" class="page-accents" aria-hidden="true">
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



.light {
  position: absolute;
  width: 660px;
  height: 660px;
  margin: -120px 0 0 -120px;
  background: radial-gradient(closest-side, var(--c) 0%, transparent 100%);
  opacity: 0.08;
}

.dark .light {
  opacity: 0.09;
}

.light-pink {
  top: -260px;
  left: 30%;
  --c: #f35388;
}

.light-cyan {
  top: -220px;
  right: -60px;
  --c: #1dcbe2;
}
</style>
