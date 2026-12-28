// ===========================================================================
//  check_docs.mjs — sanity checks for the tutorial pages. No dependencies.
// ---------------------------------------------------------------------------
//  Run with:  node tests/check_docs.mjs      (CTest runs it too, if Node is found)
//
//  The docs have no build step, so nothing would otherwise notice a broken link, a
//  page missing from the sidebar, or a syntax error in docs.js (which blanks the
//  sidebar and highlighting on every page at once).
// ===========================================================================
import { readFileSync, readdirSync, existsSync } from "node:fs";
import { dirname, join, normalize, relative } from "node:path";
import { fileURLToPath } from "node:url";
import vm from "node:vm";

const root = join(dirname(fileURLToPath(import.meta.url)), "..");
const docs = join(root, "docs");
const problems = [];
const report = (file, message) => problems.push(`${relative(root, file)}: ${message}`);

const pagesIn = (dir) =>
  readdirSync(join(docs, dir)).filter((f) => f.endsWith(".html")).map((f) => join(docs, dir, f));
const chapters = pagesIn("chapters");
const pages = [join(docs, "index.html"), ...chapters, ...pagesIn("appendix")];
const html = new Map(pages.map((p) => [p, readFileSync(p, "utf8")]));
const idsIn = (text) => new Set([...text.matchAll(/\bid="([^"]+)"/g)].map((m) => m[1]));

// 1. docs.js parses.
const script = join(docs, "js", "docs.js");
const js = readFileSync(script, "utf8");
try { new vm.Script(js); } catch (e) { report(script, `syntax error: ${e.message}`); }

// 2. Links between pages, and to anchors within them, lead somewhere.
for (const [page, text] of html) {
  for (const [, link] of text.matchAll(/\b(?:href|src)="([^"]+)"/g)) {
    if (/^(https?:|mailto:|data:)/.test(link)) continue;
    const [path, anchor] = link.split("#");
    const target = path ? normalize(join(dirname(page), path)) : page;
    if (!existsSync(target)) report(page, `broken link: ${link}`);
    else if (anchor && html.has(target) && !idsIn(html.get(target)).has(anchor))
      report(page, `no such anchor: ${link}`);
  }
}

// 3. Every chapter is in the sidebar manifest, follows the page shape from CLAUDE.md,
//    and points at a demo that exists.
for (const page of chapters) {
  const slug = page.split(/[\\/]/).pop().replace(".html", "");
  const text = html.get(page);
  if (!js.includes(`"${slug}"`)) report(page, "missing from the chapter manifest in docs.js");
  if (!existsSync(join(root, "chapters", slug, "main.cpp"))) report(page, "has no matching demo");
  if (!/<code class="cpp">(?!\s*\.\/build)/.test(text)) report(page, "shows no implementation code");
  for (const heading of ["Goal", "Run it", "Experiments", "Takeaways"])
    if (!new RegExp(`<h2[^>]*>[^<]*${heading}`).test(text)) report(page, `has no "${heading}" section`);
}

// 4. Every diagram and canvas says what it shows, for readers who can't see it.
for (const [page, text] of html)
  for (const [tag] of text.matchAll(/<(?:svg|canvas)\b[^>]*>/g))
    if (!/aria-label=|aria-hidden=/.test(tag)) report(page, `no aria-label on ${tag.slice(0, 60)}`);

if (problems.length) {
  console.error(problems.join("\n"));
  console.error(`\n${problems.length} problem(s) in ${pages.length} pages.`);
  process.exit(1);
}
console.log(`docs ok: ${pages.length} pages checked.`);
