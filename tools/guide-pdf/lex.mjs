import { readFileSync } from "node:fs";
import { marked } from "marked";

const markdown = readFileSync(process.argv[2], "utf8");
process.stdout.write(JSON.stringify(marked.lexer(markdown)));
