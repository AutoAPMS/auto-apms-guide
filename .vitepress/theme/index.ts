import type { Theme } from 'vitepress'
import DefaultTheme from 'vitepress/theme'
import { h } from 'vue'
import 'virtual:group-icons.css'
import '@fontsource-variable/oxanium'
import { enhanceAppWithTabs } from 'vitepress-plugin-tabs/client'
import './custom.css'
import HomeBackdrop from './HomeBackdrop.vue'
import HomeFooter from './HomeFooter.vue'
import HomePitch from './HomePitch.vue'
import HomeShowcase from './HomeShowcase.vue'
import PageAccents from './PageAccents.vue'

export default {
    extends: DefaultTheme,
    Layout() {
        return h(DefaultTheme.Layout, null, {
            'layout-top': () => h(PageAccents),
            'home-hero-before': () => h(HomeBackdrop),
            'home-features-before': () => [h(HomePitch), h(HomeShowcase)],
            'layout-bottom': () => h(HomeFooter)
        })
    },
    enhanceApp({ app }) {
        enhanceAppWithTabs(app)
    }
} satisfies Theme
