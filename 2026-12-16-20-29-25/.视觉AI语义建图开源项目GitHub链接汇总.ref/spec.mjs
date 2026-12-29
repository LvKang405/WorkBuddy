import { readFileSync } from 'node:fs';

const DATA = JSON.parse(
  readFileSync('C:/Users/Administrator/WorkBuddy/2026-12-16-20-29-25/.sheet-materials/20261216_205111/projects.json', 'utf8')
);

// 统计每个类别的项目数（用于分类统计区块）
const catOrder = ['SLAM与融合','视觉AI','点云处理','地面提取','地形分析','语义地图','导航'];
const catCount = {};
for (const c of catOrder) catCount[c] = DATA.filter(d => d.category === c).length;

// 主明细表：第1行标题，第2行表头，第3行起数据
const header = ['序号','项目名称','类别','GitHub 链接','推荐级别','论文/出处','License','ROS2 支持','Jetson 适配','仓库性质','说明'];
const rows = [
  [{ v: '视觉AI + 激光雷达语义建图 开源项目 GitHub 链接清单（共 47 个仓库）', style: 'title' }],
  header.map(h => ({ v: h, style: 'th' })),
  ...DATA.map((d, i) => [
    { v: i + 1, style: 'tdc' },
    { v: d.name, style: 'tdb' },
    { v: d.category, style: 'tdc' },
    { v: d.url, style: 'link', link: d.url },
    { v: d.grade, style: 'tdc' },
    { v: d.venue, style: 'tdc' },
    { v: d.license, style: 'tdc' },
    { v: d.ros2, style: 'tdl' },
    { v: d.jetson, style: 'tdc' },
    { v: d.official, style: 'tdl' },
    { v: d.note, style: 'tdl' },
  ]),
];

// 分类统计放在同一 sheet 右侧（M列起），用 COUNTIF 引用明细类别列 C3:C49
const statStartRow = 2; // rows 下标 2 = 第3行
const statHeader = { v: '类别', style: 'th' }, statNum = { v: '项目数', style: 'th' };
rows[statStartRow][12] = statHeader; // M3
rows[statStartRow][13] = statNum;    // N3
catOrder.forEach((c, idx) => {
  const r = rows[statStartRow + 1 + idx] || (rows[statStartRow + 1 + idx] = []);
  r[12] = { v: c, style: 'tdc' };
  r[13] = { f: `=COUNTIF($C$3:$C$49,M${statStartRow + 2 + idx})`, style: 'tdc' };
});
// 合计行
const totalRow = rows[statStartRow + 1 + catOrder.length] || (rows[statStartRow + 1 + catOrder.length] = []);
totalRow[12] = { v: '合计', style: 'sum' };
totalRow[13] = { f: '=COUNTA($B$3:$B$49)', style: 'sum' };

export default {
  sheets: [
    {
      name: 'GitHub链接清单',
      rows,
      styles: {
        title: { bold: true, size: 14, color: '#FFFFFF', fill: '#2F5597', align: 'left', valign: 'center' },
        th: { bold: true, color: '#FFFFFF', fill: '#4472C4', align: 'center', valign: 'center', wrap: true, border: 'thin' },
        tdc: { align: 'center', valign: 'center', border: 'thin', wrap: true },
        tdl: { align: 'left', valign: 'center', border: 'thin', wrap: true },
        tdb: { align: 'left', valign: 'center', border: 'thin', bold: true },
        link: { align: 'left', valign: 'center', border: 'thin', color: '#0563C1', underline: true },
        sum: { bold: true, align: 'center', valign: 'center', fill: '#D9E2F3', border: 'thin' },
      },
      merges: ['A1:K1'],
      freeze: { rows: 2, cols: 0 },
      filter: 'A2:K49',
      columns: {
        A: 6, B: 26, C: 12, D: 52, E: 10, F: 18, G: 14, H: 22, I: 12, J: 20, K: 46,
        M: 14, N: 10,
      },
      rowHeights: { '1': 30, '2': 26 },
      conditionalFormats: [
        { range: 'E3:E49', op: '==', value: 'A', style: { fill: '#C6EFCE', color: '#006100' } },
        { range: 'E3:E49', op: '==', value: 'A-', style: { fill: '#C6EFCE', color: '#006100' } },
        { range: 'E3:E49', op: '==', value: 'B', style: { fill: '#FFEB9C', color: '#9C6500' } },
        { range: 'E3:E49', op: '==', value: 'C', style: { fill: '#FFC7CE', color: '#9C0006' } },
      ],
    },
  ],
};
