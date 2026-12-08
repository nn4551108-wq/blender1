#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2023 Blender Authors
#
# SPDX-License-Identifier: GPL-2.0-or-later
__all__ = (
    "print_notes",
)

import concurrent.futures
import re
import sys

import requests

MAX_WORKERS = 8


class ReleaseLogLine:
    """
    Class containing the information of a single line of the release log

    Instance attributes:

    * line: (str) the original line used to create this log line
    * issue_id: (int or None) the extracted issue id associated with this log
               line. Can be None if the log line isn't associated with a issue.
    * commit_id: (str or None) the extracted commit id associated with this log
               line. Only filled when no ``issue_id`` could be found.
    * ref: (str) ``issue_id`` or ``commit_id`` of this line, including ``T`` for issues
            or ``D`` for diffs.
    * title: (str) title of this log line. When constructed this attribute is
            an empty string. The called needs to retrieve the title from the
            backend.
    * url: (str) url of the ticket issue or commit.
    """

    def __init__(self, line: str, issue_repo=None, issue_id=None, commit_repo=None, commit_id=None):
        self.line = line
        self.issue_id = issue_id
        self.issue_repo = issue_repo
        self.commit_id = commit_id
        self.commit_repo = commit_repo
        base_url = "https://projects.blender.org"
        if self.issue_id:
            self.ref = f"#{self.issue_id}"
            self.url = f"{base_url}/{self.issue_repo}/issues/{self.issue_id}"
        else:
            self.ref = f"{self.commit_id}"
            self.url = f"{base_url}/{self.commit_repo}/commit/{self.commit_id}"

        self.title = ""

    def __format_as_html(self) -> str:
        return f"  <li>{self.title} [<a href=\"{self.url}\">{self.ref}</a>]</li>"

    def __format_as_text(self) -> str:
        return f"* {self.title} [{self.ref}]"

    def __format_as_steam(self) -> str:
        return f"* {self.title} ([url={self.url}]{self.ref}[/url])"

    def __format_as_markdown(self) -> str:
        if self.issue_id:
            return f"* {self.title} ({self.issue_repo}#{self.issue_id})"
        else:
            return f"* {self.title} ({self.commit_repo}@{self.commit_id})"

    def format(self, format: str) -> str:
        """
        Format this line

        :attr format: the desired format. Possible values are 'text', 'steam' or 'html'
        :type string:
        """
        if format == 'html':
            return self.__format_as_html()
        elif format == 'steam':
            return self.__format_as_steam()
        elif format == 'markdown':
            return self.__format_as_markdown()
        else:
            return self.__format_as_text()


def release_log_lines_from_row(line: str) -> list[ReleaseLogLine]:
    items = line.split("|")
    # Grab all items that look like repo/repo#issue_id in the reports column (repo defaults to blender/blender).
    issues = re.findall(r"([\w.-]+/[\w.-]+)?#(\d+)", items[1])
    if issues:
        # If there are any issues, only print them, and not commits (since
        # followup fixes may be needed for the same report).
        return [ReleaseLogLine(line, issue_repo=repo or "blender/blender", issue_id=issue_id)
                for repo, issue_id in issues]
    else:
        # Grab all items that look like repo/repo@commit_id in the commits column (repo defaults to blender/blender).
        commits = re.findall(r"(?:([\w.-]+/[\w.-]+)@)?\b([0-9a-f]{7,40})\b", items[3])
        return [ReleaseLogLine(line, commit_repo=repo or "blender/blender", commit_id=commit_id)
                for repo, commit_id in commits]


def format_title(title: str) -> str:
    title = title.strip()
    if not title.endswith("."):
        title = title + "."
    return title


def extract_release_notes(version: str, issue: str):
    """
    Extract all release notes logs

    # Process

    1. Retrieval of description of the given `issue_id`.
    2. Find rows for the given `version` and convert to `ReleaseLogLine`.
    3. based on the associated issue or commit retrieves the title of the log
       line.
    """
    base_url = "https://projects.blender.org/api/v1/repos"
    issues_url = base_url + "/blender/blender/issues/"
    headers = {'accept': 'application/json'}

    response = requests.get(issues_url + issue[1:], headers=headers)
    description = response.json()["body"]

    lines = description.split("\n")
    start_index = lines.index(f"## Blender {version}")
    lines = lines[start_index + 1:]
    log_lines = []
    for line in lines:
        if not line.strip():
            continue
        if line.startswith("| **Report**"):
            continue
        if line.startswith("## Blender"):
            break
        if line.find("| -- |") != -1:
            continue

        log_lines += release_log_lines_from_row(line)

    def log_line_title_set(log_line: ReleaseLogLine) -> ReleaseLogLine:
        if log_line.issue_id:
            issue_url = f"{base_url}/{log_line.issue_repo}/issues/{log_line.issue_id}"
            response = requests.get(issue_url, headers=headers)
            if response.status_code != 200:
                raise ValueError("Issue not found: " + str(log_line.issue_id))

            log_line.title = format_title(response.json()["title"])
        elif log_line.commit_id:
            commit_url = f"{base_url}/{log_line.commit_repo}/git/commits/{log_line.commit_id}"
            response = requests.get(commit_url, headers=headers)
            if response.status_code != 200:
                raise ValueError("Commit not found: " + log_line.commit_id)

            commit_message = response.json()['commit']['message']
            commit_title = commit_message.split("\n")[0]
            log_line.title = format_title(commit_title)
        return log_line

    with concurrent.futures.ThreadPoolExecutor(max_workers=MAX_WORKERS) as executor:
        for i, _ in enumerate(executor.map(log_line_title_set, log_lines), 1):
            print(f"\r[{'#' * (i * 40 // len(log_lines)):<40}] {i}/{len(log_lines)}", end="", file=sys.stderr)
        print(file=sys.stderr)
    return log_lines


def print_notes(version: str, format: str, issue: str, sort: bool):
    """
        Generate and print the release notes to the console.
    """
    if format == 'html':
        print("<ul>")
    if format == 'steam':
        print("[ul]")
    log_items = extract_release_notes(version=version, issue=issue)
    if sort:
        log_items = sorted(log_items, key=lambda log_item: log_item.title.lower())
    for log_item in log_items:
        print(log_item.format(format=format))
    if format == 'html':
        print("</ul>")
    if format == 'steam':
        print("[/ul]")
