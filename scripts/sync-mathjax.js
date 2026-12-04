/* global hexo */
'use strict';

// hexo-math 把 {% mathjax %} 注册为异步 tag。Nunjucks 为每个异步 tag 嵌套一层回调，
// 一篇文章里的公式多到约 800 个时渲染会 "Maximum call stack size exceeded"。
// 这里改为同步 tag：先输出占位符并在后台转换，after_post_render 时再把 SVG 换回去。
const mathjaxFn = require('hexo-math/lib/mathjax')(hexo);

const pending = new Map();
let seq = 0;
const rPlaceholder = /HEXOMATHJAXPH(\d+)E/g;

hexo.extend.tag.unregister('mathjax');
hexo.extend.tag.register('mathjax', function (args, content) {
  const id = String(seq++);
  // 先接住 rejection，等替换时再抛出，避免 Node 因未处理的 rejection 直接退出
  pending.set(id, mathjaxFn.call(this, args, content).then(
    html => ({ html }),
    error => ({ error })
  ));
  return `HEXOMATHJAXPH${id}E`;
}, { ends: true });

// 优先级 0：先于 hexo 的 excerpt 与 Fluid 主题的 after_post_render 过滤器执行
hexo.extend.filter.register('after_post_render', async data => {
  if (typeof data.content !== 'string') return data;
  const ids = [...new Set([...data.content.matchAll(rPlaceholder)].map(m => m[1]))];
  if (!ids.length) return data;

  const results = new Map();
  for (const id of ids) {
    const job = pending.get(id);
    if (!job) continue;
    pending.delete(id);
    const { html, error } = await job;
    if (error) throw error;
    results.set(id, html);
  }
  data.content = data.content.replace(rPlaceholder, (m, id) => results.has(id) ? results.get(id) : m);
  return data;
}, 0);
