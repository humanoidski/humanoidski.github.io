import { readFile } from "node:fs/promises";
export const get = (path) => readFile(new URL("../" + path, import.meta.url));
