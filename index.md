---
layout: default
title: Posts
---

<div class="intro">
  Engineering notes on autonomous driving planning &amp; control, numerical optimization in C++17, ROS 2 / Nav2 debugging, and mobile robot localization.
</div>

<ul class="post-list">
{% for post in site.posts %}
  <li>
    <span class="post-date">{{ post.date | date: "%Y-%m-%d" }}</span>
    <a class="post-link" href="{{ post.url | relative_url }}">{{ post.title }}</a>
  </li>
{% endfor %}
</ul>
