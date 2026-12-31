import type { NextConfig } from "next";

const nextConfig: NextConfig = {
  reactStrictMode: true,
  transpilePackages: ["zenoh-ros-web"],
};

export default nextConfig;
