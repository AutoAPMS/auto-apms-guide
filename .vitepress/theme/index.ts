import type { Theme } from 'vitepress'
import DefaultTheme from 'vitepress/theme'
import { h } from 'vue'
import 'virtual:group-icons.css'
import '@fontsource-variable/oxanium'
import { enhanceAppWithTabs } from 'vitepress-plugin-tabs/client'
import './custom.css'
import HomeShowcase from './HomeShowcase.vue'

export default {
    extends: DefaultTheme,
    Layout() {
        return h(DefaultTheme.Layout, null, {
            'home-features-before': () => h(HomeShowcase)
        })
    },
    enhanceApp({ app }) {
        enhanceAppWithTabs(app)
    }
} satisfies Theme
