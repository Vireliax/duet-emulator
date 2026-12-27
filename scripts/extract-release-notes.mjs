#!/usr/bin/env node
import fs from "node:fs";

const [version, changelogPath = "CHANGELOG.md"] = process.argv.slice(2);

if (!version) {
  console.error("Usage: node scripts/extract-release-notes.mjs <version> [changelog]");
  process.exit(1);
}

const escapeRegex = (value) => value.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");
const text = fs.readFileSync(changelogPath, "utf8").replace(/\r\n/g, "\n");
const heading = new RegExp("^## \\[" + escapeRegex(version) + "\\](?: - .*)?$", "m");
const match = heading.exec(text);

if (!match) {
  console.error("No changelog section found for version " + version + " in " + changelogPath);
  process.exit(1);
}

const rest = text.slice(match.index + match[0].length).replace(/^\n+/, "");
const nextHeading = rest.search(/^## \[/m);
const notes = (nextHeading === -1 ? rest : rest.slice(0, nextHeading)).trim();

if (!notes) {
  console.error("Changelog section for " + version + " is empty");
  process.exit(1);
}

process.stdout.write(notes + "\n");
