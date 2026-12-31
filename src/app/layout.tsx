import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "MagicReach — Robotic Workspace & Kinematic Analysis",
  description:
    "Upload URDFs or choose from 12 industrial, medical, and hobbyist arms to analyze useful 3D workspaces, optimize mounting configurations, and export kinematic reports.",
};

export default function RootLayout({
  children,
}: Readonly<{
  children: React.ReactNode;
}>) {
  return (
    <html lang="en" className="dark">
      <body className="bg-[#0e1014] text-[#e6e8ec] antialiased selection:bg-sky-500/25 selection:text-white overflow-hidden">
        {children}
      </body>
    </html>
  );
}
