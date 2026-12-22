# VictorLiu0725.github.io

Personal engineering blog hosted on GitHub Pages (`https://victorliu0725.github.io`).

## How to publish a new post

1. Add a Markdown file under `_posts/YYYY-MM-DD-your-slug.md` with frontmatter:
   ```yaml
   ---
   layout: post
   title: "Your Post Title"
   date: 2026-12-22
   tags: [robotics, cpp]
   math: true   # optional, enables KaTeX
   ---
   ```
2. Put images in `assets/images/` and reference them as `![caption](/assets/images/file.png)`.
3. Commit and push to `main`. GitHub Pages builds and deploys automatically within ~30 seconds.
