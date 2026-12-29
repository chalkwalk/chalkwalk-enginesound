import type { ReactNode } from 'react';
import Link from '@docusaurus/Link';
import Layout from '@theme/Layout';
import styles from './index.module.css';

export default function Home(): ReactNode {
  return (
    <Layout title="Engine sound from geometry" description="A C++ library that works out an engine's sound from its geometry. No recordings.">
      <header className={styles.hero}>
        <h1>The sound of an engine, worked out from its geometry</h1>
        <p>Firing order, pipe lengths, silencers, turbo. No recordings. A C++17 library for games, and a lab to play with it.</p>
        <div className={styles.buttons}>
          <Link className="button button--primary button--lg" to="pathname:///lab/index.html">
            Try it in your browser
          </Link>
          <Link className="button button--secondary button--lg" to="/docs/intro">
            Read the manual
          </Link>
        </div>
        <Link to="pathname:///lab/index.html">
          <img src="/img/lab.png" alt="The lab: the spectrogram of an inline four run up to its limiter, with its geometry beside it" className={styles.picture} />
        </Link>
      </header>
    </Layout>
  );
}
