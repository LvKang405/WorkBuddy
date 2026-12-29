import { readFileSync } from 'node:fs';

const MAT = 'C:/Users/Administrator/WorkBuddy/2026-12-21-19-36-33/.sheet-materials/20261221_204850';

function parseCsv(p) {
  const txt = readFileSync(p, 'utf-8').replace(/^\uFEFF/, '').trim();
  return txt.split(/\r?\n/).map(line => line.split(','));
}

const charCsv = parseCsv(`${MAT}/角色命座等级武器清单.csv`);
const wepCsv = parseCsv(`${MAT}/武器精炼等级清单.csv`);

const num = v => (v === '' || v === undefined ? null : Number(v));
const cell = (v, style) => ({ v, style });
const ncell = (v, style) => (v === null ? { v: null, style } : { v: Number(v), style });

// ===== 角色清单 =====
const charHeader = charCsv[0]; // 角色,等级,命座,武器Lv,精炼,备注
const charData = charCsv.slice(1);
const charRows = [
  charHeader.map(h => ({ v: h, style: 'th' })),
  ...charData.map(r => [
    cell(r[0], 'td'),
    ncell(r[1], 'td'),
    ncell(r[2], 'td'),
    ncell(r[3], 'td'),
    ncell(r[4], 'td'),
    cell(r[5] || '', 'note'),
  ]),
];

// ===== 武器清单 =====
const wepHeader = wepCsv[0]; // 图,序号,星级,武器名称,类型,精炼,等级,名称置信度,来源判断(推测)
const wepData = wepCsv.slice(1);
const wepRows = [
  wepHeader.map(h => ({ v: h, style: 'th' })),
  ...wepData.map(r => [
    cell(r[0], 'td'),
    ncell(r[1], 'td'),
    ncell(r[2], 'td'),
    cell(r[3], 'td'),
    cell(r[4], 'td'),
    ncell(r[5], 'td'),
    ncell(r[6], 'td'),
    cell(r[7] || '', 'td'),
    cell(r[8] || '', 'td'),
  ]),
];

export default {
  sheets: [
    {
      name: '角色命座等级武器清单',
      rows: charRows,
      styles: {
        th: { bold: true, fill: '#4472C4', color: '#FFFFFF', align: 'center', valign: 'center', border: 'thin' },
        td: { align: 'center', valign: 'center', border: 'thin' },
        note: { align: 'left', valign: 'center', border: 'thin', wrap: true },
      },
      freeze: { rows: 1, cols: 1 },
      filter: `A1:F${charRows.length}`,
      columns: { A: 16, B: 9, C: 9, D: 10, E: 9, F: 34 },
      conditionalFormats: [
        { range: `C2:C${charRows.length}`, op: '==', value: 6, style: { fill: '#C6EFCE', color: '#006100', bold: true } },
        { range: `E2:E${charRows.length}`, op: '==', value: 5, style: { fill: '#FFF2CC', color: '#9C6500' } },
      ],
    },
    {
      name: '武器精炼等级清单',
      rows: wepRows,
      styles: {
        th: { bold: true, fill: '#4472C4', color: '#FFFFFF', align: 'center', valign: 'center', border: 'thin' },
        td: { align: 'center', valign: 'center', border: 'thin' },
      },
      freeze: { rows: 1, cols: 1 },
      filter: `A1:I${wepRows.length}`,
      columns: { A: 8, B: 8, C: 8, D: 18, E: 10, F: 8, G: 8, H: 20, I: 16 },
      conditionalFormats: [
        { range: `C2:C${wepRows.length}`, op: '==', value: 5, style: { fill: '#FFF2CC', color: '#9C6500', bold: true } },
        { range: `F2:F${wepRows.length}`, op: '==', value: 5, style: { fill: '#C6EFCE', color: '#006100' } },
      ],
    },
  ],
};
