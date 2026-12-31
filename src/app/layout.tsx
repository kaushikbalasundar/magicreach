import type { Metadata } from "next";
import "./globals.css";

export const metadata: Metadata = {
  title: "MagicReach — AI Robotic Workspace & Kinematic Reach Studio",
  description:
    "Upload URDFs or pick from 12 industrial, medical, and hobbyist arms. Describe constraints in natural language, visualize useful 3D workspaces, envision optimal mounts, and export kinematic reports.",
};

export default function RootLayout({
  children,
}: Readonly<{
  children: React.ReactNode;
}>) {
  return (
    <html lang="en" className="dark">
      <body className="bg-[#070b14] text-slate-100 antialiased selection:bg-sky-500/30 selection:text-sky-100 overflow-hidden">
        {children}
      </body>
    </html>
  );
}
