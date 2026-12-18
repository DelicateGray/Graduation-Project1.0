// Render the same validated data used for the manuscript's Markdown and LaTeX tables.
import fs from "node:fs/promises";
import os from "node:os";
import path from "node:path";
import { createRequire } from "node:module";
import { pathToFileURL } from "node:url";

const [, , input, output, previewDir] = process.argv;
if (!input || !output) throw new Error("Usage: node renderer.mjs input.json output.xlsx [previewDir]");
const work = await fs.mkdtemp(path.join(os.tmpdir(), "scenario-xlsx-"));
const junction = path.join(work, "node_modules");
const deps = path.resolve(path.dirname(process.execPath), "..", "node_modules");
const payload = JSON.parse(await fs.readFile(input, "utf8"));

function col(i) {
  let result = "";
  for (++i; i > 0; i = Math.floor((i - 1) / 26))
    result = String.fromCharCode(65 + (i - 1) % 26) + result;
  return result;
}

function chars(text) {
  return [...String(text ?? "")].reduce((n, c) => n + (c.codePointAt(0) > 254 ? 2 : 1), 0);
}

try {
  await fs.symlink(deps, junction, process.platform === "win32" ? "junction" : "dir");
  const require = createRequire(path.join(work, "resolve.cjs"));
  const { SpreadsheetFile, Workbook } = await import(pathToFileURL(require.resolve("@oai/artifact-tool")));
  const wb = Workbook.create();
  const font = "Microsoft YaHei";
  for (const content of payload.sheets) {
    const sh = wb.worksheets.add(content.name);
    sh.showGridLines = false;
    const last = col(content.headers.length - 1);
    const end = content.rows.length + 5;
    sh.getRange(`A2:${last}${end}`).format.font = { name: font, size: 10, color: "#1D3443" };
    sh.getRange("A2").values = [[content.title]];
    sh.getRange("A2").format.font = { name: font, size: 15, bold: true, color: "#19394A" };
    sh.getRange("A2").format.rowHeightPx = 31;
    const note = sh.getRange(`A3:${last}3`);
    note.merge();
    sh.getRange("A3").values = [[content.note]];
    note.format.font = { name: font, size: 10, italic: true, color: "#456474" };
    note.format.wrapText = true;
    note.format.verticalAlignment = "center";
    let sheetWidth = 0;
    sh.getRange(`A5:${last}5`).values = [content.headers];
    const hdr = sh.getRange(`A5:${last}5`);
    hdr.format.fill = "#295468";
    hdr.format.font = { name: font, color: "#FFFFFF", bold: true, size: 10 };
    hdr.format.horizontalAlignment = "center";
    hdr.format.verticalAlignment = "center";
    hdr.format.wrapText = true;
    hdr.format.rowHeightPx = 38;
    if (content.rows.length) {
      sh.getRange(`A6:${last}${end}`).values = content.rows;
      sh.getRange(`A6:${last}${end}`).format.rowHeightPx = 25;
    }
    for (let i = 0; i < content.headers.length; ++i) {
      const column = col(i), data = content.rows.map(r => r[i]);
      const header = content.headers[i];
      const textWidth = Math.max(10, chars(header), ...data.filter(x => typeof x === "string").map(chars));
      const width = Math.min(500, Math.max(85, (textWidth + 3) * 7.5));
      sheetWidth += width;
      sh.getRange(`${column}5`).format.columnWidthPx = width;
      if (!data.length) continue;
      const range = sh.getRange(`${column}6:${column}${end}`);
      const numeric = data.some(x => typeof x === "number");
      if (numeric) {
        const fractional = data.some(x => typeof x === "number" && !Number.isInteger(x));
        const digits = header.includes(" p") ? "0.0000" : "0.00";
        range.format.numberFormat = content.percent_cols?.includes(i) ? "0.0%" :
          fractional || /均值|SD|\(m\)|\(s\)|\(ms\)|^P[0-9]+$/.test(header) ? digits : "#,##0";
      }
      if (data.some(x => typeof x === "string" && (x.includes("\n") || chars(x)*7.5 > width))) {
        range.format.wrapText = true;
        for (let j = 0; j < data.length; ++j) {
          const value = data[j];
          if (typeof value !== "string") continue;
          const lines = value.split("\n").reduce((n, line) =>
            n + Math.max(1, Math.ceil((chars(line)*7.5 + 10) / width)), 0);
          if (lines > 1) sh.getRange(`A${j + 6}`).format.rowHeightPx = Math.min(150, 19*lines+5);
        }
      }
    }
    note.format.rowHeightPx = 7 + 20*Math.max(1,Math.ceil((chars(content.note)*8+30)/sheetWidth));
    if (content.rows.length > 15) sh.freezePanes.freezeRows(5);
  }
  wb.recalculate();
  const region = await wb.inspect({ kind:"region", sheetId:payload.sheets[0].name,
    range:"A5:E7", maxChars:1000, tableMaxRows:3, tableMaxCols:5 });
  console.log(region.ndjson);
  const errors = await wb.inspect({kind:"match",searchTerm:"#REF!|#DIV/0!|#VALUE!|#NAME\\?|#N/A|#NUM!",
    options:{useRegex:true,maxResults:10},maxChars:800});
  console.log(errors.ndjson);
  if (previewDir) await fs.mkdir(previewDir,{recursive:true});
  for (const content of payload.sheets) {
    const preview = await wb.render({sheetName:content.name,range:`A1:${col(content.headers.length-1)}${Math.min(content.rows.length+5,10)}`,
                                      scale:.85,format:"png"});
    if (previewDir) await fs.writeFile(path.join(previewDir,content.name + ".png"),
                                       new Uint8Array(await preview.arrayBuffer()));
  }
  await fs.mkdir(path.dirname(output),{recursive:true});
  const result = await SpreadsheetFile.exportXlsx(wb);
  const staged = path.join(work, "report.xlsx");
  await result.save(staged);
  await fs.copyFile(staged, output);
} finally {
  await fs.unlink(junction).catch(async () => {
    await fs.rmdir(junction).catch(() => {});
  });
  // Only files generated in this invocation's unique working directory remain.
  for (const file of await fs.readdir(work, {withFileTypes:true})) {
    if (file.isFile()) await fs.unlink(path.join(work,file.name));
  }
  await fs.rmdir(work);
}
