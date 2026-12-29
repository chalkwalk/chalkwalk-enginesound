import { themes as prismThemes } from 'prism-react-renderer';
import type { Config } from '@docusaurus/types';
import type * as Preset from '@docusaurus/preset-classic';

const config: Config = {
  title: 'chalkwalk-enginesound',
  favicon: 'img/icon.svg',
  tagline: 'The sound of an engine, worked out from its geometry',

  future: {
    v4: true,
  },

  url: 'https://enginesound.chalkwalkmusic.com',
  baseUrl: '/',

  organizationName: 'chalkwalk',
  projectName: 'chalkwalk-enginesound',

  onBrokenLinks: 'throw',

  i18n: {
    defaultLocale: 'en',
    locales: ['en'],
  },

  presets: [
    [
      'classic',
      {
        docs: {
          sidebarPath: './sidebars.ts',
          routeBasePath: 'docs',
          editUrl: 'https://github.com/chalkwalk/chalkwalk-enginesound/tree/main/website/',
        },
        blog: false,
        theme: {
          customCss: './src/css/custom.css',
        },
      } satisfies Preset.Options,
    ],
  ],

  themeConfig: {
    colorMode: { respectPrefersColorScheme: true },
    navbar: {
      title: 'enginesound',
      items: [
        { type: 'docSidebar', sidebarId: 'docsSidebar', position: 'left', label: 'Manual' },
        { href: 'pathname:///lab/index.html', label: 'Try it', position: 'left' },
        { href: 'https://github.com/chalkwalk/chalkwalk-enginesound', label: 'GitHub', position: 'right' },
      ],
    },
    footer: {
      style: 'dark',
      copyright: `MIT licence. Copyright &copy; ${new Date().getFullYear()} ChalkWalk.`,
    },
    prism: {
      theme: prismThemes.github,
      darkTheme: prismThemes.dracula,
      additionalLanguages: ['bash', 'cmake', 'cpp', 'json'],
    },
  } satisfies Preset.ThemeConfig,
};

export default config;
