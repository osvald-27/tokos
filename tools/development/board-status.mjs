#!/usr/bin/env node
import { execSync } from 'node:child_process';

function ghJson(cmd) {
  const out = execSync(cmd, { encoding: 'utf8' });
  return JSON.parse(out);
}

const repo = ghJson('gh repo view --json nameWithOwner').nameWithOwner;
const milestones = ghJson(`gh api repos/${repo}/milestones?state=all`);
const issues = ghJson('gh issue list --state all --limit 500 --json number,title,state,milestone');

const closedTotal = issues.filter(i => i.state === 'CLOSED').length;
const openTotal = issues.filter(i => i.state === 'OPEN').length;

console.log('====================================================================');
console.log(' TOKOS — GITHUB ISSUES & MILESTONES STATUS REPORT');
console.log('====================================================================\n');
console.log(`GITHUB ISSUES SUMMARY: ${issues.length} total | ${closedTotal} CLOSED | ${openTotal} OPEN\n`);

milestones.sort((a, b) => a.number - b.number);

for (const m of milestones) {
  const mIssues = issues
    .filter(i => i.milestone && i.milestone.number === m.number)
    .sort((a, b) => a.number - b.number);
  const mClosed = mIssues.filter(i => i.state === 'CLOSED').length;
  const mOpen = mIssues.filter(i => i.state === 'OPEN').length;

  console.log(`--- Milestone: ${m.title} (${mClosed} closed, ${mOpen} open) ---`);
  for (const issue of mIssues) {
    const padState = issue.state === 'CLOSED' ? 'CLOSED' : 'OPEN  ';
    const padNum = `#${issue.number}`.padEnd(4, ' ');
    console.log(`  [${padState}] ${padNum} ${issue.title}`);
  }
  console.log('');
}

const unscheduled = issues.filter(i => !i.milestone).sort((a, b) => a.number - b.number);
if (unscheduled.length > 0) {
  console.log(`--- Unassigned Milestone (${unscheduled.length}) ---`);
  for (const issue of unscheduled) {
    const padState = issue.state === 'CLOSED' ? 'CLOSED' : 'OPEN  ';
    const padNum = `#${issue.number}`.padEnd(4, ' ');
    console.log(`  [${padState}] ${padNum} ${issue.title}`);
  }
  console.log('');
}
